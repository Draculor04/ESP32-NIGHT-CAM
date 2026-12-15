#include <esp_camera.h>
#include <driver/ledc.h>
#include <SPI.h>
#include <USB.h>
#include <USBCDC.h>
#include <USBMSC.h>
#include <tusb.h>
#include <driver/sdmmc_host.h>
#include <sdmmc_cmd.h>
#include <diskio_impl.h>
#include <diskio_sdmmc.h>
#include <ff.h>
#include <img_converters.h>
#include <Ticker.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_heap_caps.h>
#include <esp_system.h>

SET_LOOP_TASK_STACK_SIZE(16 * 1024);

constexpr char PHOTO_AP_PASSWORD[] = "11111111";

// M130T-240240-RGB-7 V1.1, ST7789 без вывода CS.
const int TFT_SCL = 21, TFT_SDA = 47, TFT_RES = 41, TFT_DC = 42;
const SPISettings tftSPI(16000000, MSBFIRST, SPI_MODE3);
const bool flip180 = false;
const int xStart = flip180 ? 0 : 80;

constexpr int IR_PIN = 1;
// Камера использует таймер 0 и канал 0 для XCLK.
constexpr ledc_mode_t IR_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t IR_TIMER = LEDC_TIMER_1;
constexpr ledc_channel_t IR_CHANNEL = LEDC_CHANNEL_2;
constexpr uint32_t IR_DUTY = 32;  // 12,5 % от периода при разрешении 8 бит.

void initIR() {
  ledc_timer_config_t timer = {};
  timer.speed_mode = IR_MODE;
  timer.duty_resolution = LEDC_TIMER_8_BIT;
  timer.timer_num = IR_TIMER;
  timer.freq_hz = 38000;
  timer.clk_cfg = LEDC_AUTO_CLK;
  ESP_ERROR_CHECK(ledc_timer_config(&timer));

  ledc_channel_config_t channel = {};
  channel.gpio_num = IR_PIN;
  channel.speed_mode = IR_MODE;
  channel.channel = IR_CHANNEL;
  channel.timer_sel = IR_TIMER;
  channel.duty = IR_DUTY;
  ESP_ERROR_CHECK(ledc_channel_config(&channel));
}

constexpr int BOOT_BUTTON = 0;
constexpr size_t SECTOR_SIZE = 512;
USBMSC photoDisk;
USBCDC cameraSerial;
sdmmc_card_t photoCard = {};
FATFS photoFs;
SemaphoreHandle_t cardLock;
bool cardReady = false;
bool usbReady = false;
uint32_t nextPhoto = 1;
alignas(4) uint8_t usbSectors[4096];
Ticker buttonSampler;
QueueHandle_t photoRequests;
uint32_t usbDetachedAt = 0;
bool usbRefreshPending = false;
uint32_t photoNoticeAt = 0;
uint16_t photoNoticeColor = 0;
WebServer photoWeb(80);
bool photoWifiReady = false;
size_t lastPhotoBytesSent = 0;
alignas(4) uint8_t photoReadBuffer[2048];

extern "C" bool tud_msc_is_writable_cb(uint8_t lun) {
  return false;
}

int32_t readPhotoDisk(uint32_t lba, uint32_t offset, void *buffer, uint32_t size) {
  uint64_t start = (uint64_t) lba * SECTOR_SIZE + offset;
  uint64_t capacity = (uint64_t) photoCard.csd.capacity * SECTOR_SIZE;
  if (start + size > capacity) return -1;
  if (xSemaphoreTake(cardLock, pdMS_TO_TICKS(500)) != pdTRUE) return -1;

  auto *out = static_cast<uint8_t *>(buffer);
  uint32_t remaining = size;
  while (remaining) {
    size_t sectorOffset = start % SECTOR_SIZE;
    size_t count = (sectorOffset + remaining + SECTOR_SIZE - 1) / SECTOR_SIZE;
    if (count > sizeof(usbSectors) / SECTOR_SIZE) count = sizeof(usbSectors) / SECTOR_SIZE;
    if (sdmmc_read_sectors(&photoCard, usbSectors, start / SECTOR_SIZE, count) != ESP_OK) {
      xSemaphoreGive(cardLock);
      return -1;
    }
    size_t bytes = count * SECTOR_SIZE - sectorOffset;
    if (bytes > remaining) bytes = remaining;
    memcpy(out, usbSectors + sectorOffset, bytes);
    start += bytes;
    out += bytes;
    remaining -= bytes;
  }
  xSemaphoreGive(cardLock);
  return size;
}

void initPhotoCard() {
  pinMode(BOOT_BUTTON, INPUT_PULLUP);
  sdmmc_host_t host = SDMMC_HOST_DEFAULT();
  host.flags &= ~(SDMMC_HOST_FLAG_4BIT | SDMMC_HOST_FLAG_8BIT | SDMMC_HOST_FLAG_DDR);
  host.max_freq_khz = SDMMC_FREQ_DEFAULT;
  sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
  slot.width = 1;
  slot.clk = GPIO_NUM_39;
  slot.cmd = GPIO_NUM_38;
  slot.d0 = GPIO_NUM_40;
  esp_err_t err = sdmmc_host_init();
  if (err == ESP_OK) err = sdmmc_host_init_slot(host.slot, &slot);
  if (err == ESP_OK) err = sdmmc_card_init(&host, &photoCard);
  BYTE drive;
  if (err != ESP_OK || photoCard.csd.sector_size != SECTOR_SIZE ||
      ff_diskio_get_drive(&drive) != ESP_OK || drive != 0) {
    return;
  }
  ff_diskio_register_sdmmc(drive, &photoCard);
  FRESULT status = f_mount(&photoFs, "0:", 1);
  bool fat32 = status == FR_OK && photoFs.fs_type == FS_FAT32;
  f_mount(nullptr, "0:", 0);
  if (!fat32) {
    return;
  }
  cardLock = xSemaphoreCreateMutex();
  if (!cardLock) return;
  cardReady = true;
  photoDisk.vendorID("ESP32");
  photoDisk.productID("Camera Photos");
  photoDisk.productRevision("1.0");
  photoDisk.onRead(readPhotoDisk);
  photoDisk.onWrite([](uint32_t, uint32_t, uint8_t *, uint32_t) -> int32_t { return -1; });
  photoDisk.mediaPresent(true);
  usbReady = photoDisk.begin(photoCard.csd.capacity, SECTOR_SIZE);
}

FRESULT writeJpeg(const uint8_t *jpeg, size_t size) {
  FRESULT result = f_mkdir("0:/photos");
  if (result != FR_OK && result != FR_EXIST) return result;

  char path[32];
  FILINFO existing = {};
  do {
    if (nextPhoto > 99999) return FR_DENIED;
    snprintf(path, sizeof(path), "0:/photos/IMG%05lu.JPG", (unsigned long) nextPhoto++);
    result = f_stat(path, &existing);
  } while (result == FR_OK);
  if (result != FR_NO_FILE) return result;

  const char *temp = "0:/photos/CAPTURE.TMP";
  FIL file;
  result = f_open(&file, temp, FA_WRITE | FA_CREATE_ALWAYS);
  if (result != FR_OK) return result;
  UINT written = 0;
  result = f_write(&file, jpeg, size, &written);
  FRESULT closed = f_close(&file);
  if (result == FR_OK) result = closed;
  if (result == FR_OK && written != size) result = FR_DENIED;
  if (result == FR_OK) result = f_rename(temp, path);
  if (result == FR_OK) {
    cameraSerial.printf("Saved %s (%u bytes)\n", path + 2, written);
  } else {
    f_unlink(temp);
  }
  return result;
}

bool savePhoto(camera_fb_t *frame) {
  if (!cardReady) return false;
  if (frame->format != PIXFORMAT_RGB565 || !frame->width || !frame->height) return false;
  const size_t rowBytes = frame->width * 2;
  const size_t imageBytes = rowBytes * frame->height;
  if (frame->len < imageBytes) return false;
  uint8_t *pixels = static_cast<uint8_t *>(heap_caps_malloc(imageBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!pixels) {
    cameraSerial.println("No PSRAM for photo orientation.");
    return false;
  }

  // Горизонтальное отражение и поворот на 180° вместе меняют порядок строк.
  for (size_t y = 0; y < frame->height; ++y) {
    memcpy(pixels + y * rowBytes, frame->buf + (frame->height - 1 - y) * rowBytes, rowBytes);
  }
  camera_fb_t oriented = *frame;
  oriented.buf = pixels;
  oriented.len = imageBytes;
  uint8_t *jpeg = nullptr;
  size_t size = 0;
  const bool encoded = frame2jpg(&oriented, 90, &jpeg, &size);
  free(pixels);
  if (!encoded) {
    cameraSerial.println("JPEG encoding failed.");
    return false;
  }

  // USB-диск недоступен компьютеру, пока ESP32 меняет файловую систему.
  if (usbReady && tud_mounted() && !usbRefreshPending) {
    photoDisk.mediaPresent(false);
    tud_disconnect();
    usbDetachedAt = millis();
    usbRefreshPending = true;
  }
  xSemaphoreTake(cardLock, portMAX_DELAY);
  FRESULT result = f_mount(&photoFs, "0:", 1);
  if (result == FR_OK) result = writeJpeg(jpeg, size);
  f_mount(nullptr, "0:", 0);
  xSemaphoreGive(cardLock);
  free(jpeg);
  if (result != FR_OK) cameraSerial.printf("Photo save failed: %u\n", (unsigned) result);
  return result == FR_OK;
}

void sampleBootButton() {
  static bool lastReading = HIGH;
  static bool stable = HIGH;
  static uint32_t changedAt = 0;
  bool reading = digitalRead(BOOT_BUTTON);
  if (reading != lastReading) {
    lastReading = reading;
    changedAt = millis();
  }
  if (reading == stable || millis() - changedAt < 20) return;
  stable = reading;
  if (stable == LOW) {
    const uint8_t request = 1;
    xQueueSend(photoRequests, &request, 0);
  }
}

unsigned photoNumber(const char *name) {
  if (strlen(name) != 12 || strncmp(name, "IMG", 3) != 0 || strcmp(name + 8, ".JPG") != 0) return 0;
  unsigned number = 0;
  for (int i = 3; i < 8; i++) {
    if (name[i] < '0' || name[i] > '9') return 0;
    number = number * 10 + (name[i] - '0');
  }
  return number;
}

void showPhotoList() {
  if (!cardReady) {
    photoWeb.send(503, "text/plain; charset=utf-8", "Карта FAT32 недоступна.");
    return;
  }
  const long requested = photoWeb.arg("before").toInt();
  const unsigned before = requested > 0 && requested <= 99999 ? requested : 100000;
  constexpr unsigned pageSize = 24;
  unsigned newest[pageSize + 1] = {};
  FF_DIR dir;
  xSemaphoreTake(cardLock, portMAX_DELAY);
  FRESULT result = f_mount(&photoFs, "0:", 1);
  if (result == FR_OK) result = f_opendir(&dir, "0:/photos");
  if (result == FR_OK) {
    while (true) {
      FILINFO entry = {};
      result = f_readdir(&dir, &entry);
      xSemaphoreGive(cardLock);
      const unsigned id = photoNumber(entry.fname);
      if (result == FR_OK && !(entry.fattrib & AM_DIR) && id && id < before && id > newest[pageSize]) {
        unsigned i = pageSize;
        while (i && newest[i - 1] < id) {
          newest[i] = newest[i - 1];
          i--;
        }
        newest[i] = id;
      }
      xSemaphoreTake(cardLock, portMAX_DELAY);
      if (result != FR_OK || !entry.fname[0]) break;
    }
    f_closedir(&dir);
  }
  f_mount(nullptr, "0:", 0);
  xSemaphoreGive(cardLock);
  if (result != FR_OK && result != FR_NO_PATH) {
    photoWeb.send(500, "text/plain; charset=utf-8", "Не удалось прочитать папку photos.");
    return;
  }

  String html = F("<!doctype html><html lang='ru'><meta charset='utf-8'>"
                  "<meta name='viewport' content='width=device-width,initial-scale=1'>"
                  "<title>Фото ESP32</title><style>"
                  "body{font:17px system-ui;margin:24px auto;padding:0 16px;max-width:520px}"
                  "li{margin:14px 0}a{padding:7px 0}li a+a{margin-left:20px}"
                  "</style><h1>Фото ESP32</h1><p><a href='/'>Обновить список</a></p>");
  if (!newest[0]) html += F("<p>Снимков пока нет. Нажмите BOOT на плате.</p>");
  html += F("<ul>");
  for (unsigned i = 0; i < pageSize && newest[i]; i++) {
    char row[180];
    snprintf(row, sizeof(row), "<li><a href='/photo?id=%u'>IMG%05u.JPG</a>"
             "<a href='/photo?id=%u&amp;download=1'>Скачать</a></li>", newest[i], newest[i], newest[i]);
    html += row;
  }
  html += F("</ul>");
  if (newest[pageSize]) {
    html += F("<p><a href='/?before=");
    html += newest[pageSize - 1];
    html += F("'>Более ранние снимки</a></p>");
  }
  html += F("</html>");
  photoWeb.sendHeader("Cache-Control", "no-store");
  photoWeb.send(200, "text/html; charset=utf-8", html);
}

void sendPhotoToPhone() {
  const long id = photoWeb.arg("id").toInt();
  if (!cardReady || id <= 0 || id > 99999) {
    photoWeb.send(404, "text/plain; charset=utf-8", "Снимок не найден.");
    return;
  }
  char name[13], path[32];
  snprintf(name, sizeof(name), "IMG%05ld.JPG", id);
  snprintf(path, sizeof(path), "0:/photos/%s", name);
  FIL *file = static_cast<FIL *>(heap_caps_calloc(1, sizeof(FIL), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (!file) {
    photoWeb.send(503, "text/plain; charset=utf-8", "Временно недостаточно памяти.");
    return;
  }
  xSemaphoreTake(cardLock, portMAX_DELAY);
  FRESULT result = f_mount(&photoFs, "0:", 1);
  if (result == FR_OK) result = f_open(file, path, FA_READ);
  if (result != FR_OK) {
    f_mount(nullptr, "0:", 0);
    xSemaphoreGive(cardLock);
    free(file);
    const bool missing = result == FR_NO_FILE || result == FR_NO_PATH;
    photoWeb.send(missing ? 404 : 503, "text/plain; charset=utf-8",
                  missing ? "Снимок не найден." : "Не удалось прочитать карту.");
    return;
  }
  // Сначала считываем снимок целиком, чтобы закончить доступ к SD до отправки по Wi-Fi.
  const size_t size = f_size(file);
  constexpr size_t maxJpegSize = 512 * 1024;
  uint8_t *jpeg = nullptr;
  if (size && size <= maxJpegSize) {
    jpeg = static_cast<uint8_t *>(heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
  size_t loaded = 0;
  while (jpeg && loaded < size) {
    UINT count = 0;
    const UINT amount = min(sizeof(photoReadBuffer), size - loaded);
    result = f_read(file, photoReadBuffer, amount, &count);
    if (result != FR_OK || !count) break;
    memcpy(jpeg + loaded, photoReadBuffer, count);
    loaded += count;
  }
  f_close(file);
  f_mount(nullptr, "0:", 0);
  xSemaphoreGive(cardLock);
  free(file);
  if (!jpeg || loaded != size) {
    free(jpeg);
    photoWeb.send(503, "text/plain; charset=utf-8", "Не удалось загрузить JPG с карты.");
    return;
  }
  if (photoWeb.hasArg("download")) photoWeb.sendHeader("Content-Disposition", String("attachment; filename=") + name);
  photoWeb.setContentLength(size);
  photoWeb.send(200, "image/jpeg", "");
  WiFiClient client = photoWeb.client();
  lastPhotoBytesSent = client.write(jpeg, size);
  free(jpeg);
}

void initPhotoWifi() {
  WiFi.mode(WIFI_AP);
  photoWifiReady = WiFi.softAP("ESP32-Camera", PHOTO_AP_PASSWORD);
  if (!photoWifiReady) return;
  photoWeb.on("/", HTTP_GET, showPhotoList);
  photoWeb.on("/photo", HTTP_GET, sendPhotoToPhone);
  photoWeb.begin();
}

void command(uint8_t code) {
  digitalWrite(TFT_DC, LOW);
  SPI.write(code);
  digitalWrite(TFT_DC, HIGH);
}

void setup() {
  cameraSerial.begin(115200);
  pinMode(IR_PIN, OUTPUT);
  digitalWrite(IR_PIN, LOW);

  pinMode(TFT_RES, OUTPUT);
  digitalWrite(TFT_RES, LOW);
  pinMode(TFT_DC, OUTPUT);
  SPI.begin(TFT_SCL, 14, TFT_SDA, -1);  // GPIO14 оставляем свободным, GPIO13 нужен камере.
  SPI.beginTransaction(tftSPI);
  SPI.write(0);  // Установить уровень тактовой линии до снятия сброса.
  delay(20);
  digitalWrite(TFT_RES, HIGH);
  delay(150);
  command(0x11);  // Выход из сна
  delay(120);
  command(0x3A); SPI.write(0x55);  // RGB565
  command(0x36); SPI.write(flip180 ? 0x60 : 0xA0);
  command(0x21);  // Инверсия для IPS
  command(0x2A); SPI.write16(xStart); SPI.write16(xStart + 239);
  command(0x2B); SPI.write16(0); SPI.write16(239);
  command(0x13);
  command(0x29);
  SPI.endTransaction();

  // OV5640 в штатном разъёме ESP32-S3.
  camera_config_t cam = {};
  cam.pin_pwdn = cam.pin_reset = -1;
  cam.pin_xclk = 15;
  cam.pin_sccb_sda = 4;
  cam.pin_sccb_scl = 5;
  cam.pin_d0 = 11; cam.pin_d1 = 9;
  cam.pin_d2 = 8;  cam.pin_d3 = 10;
  cam.pin_d4 = 12; cam.pin_d5 = 18;
  cam.pin_d6 = 17; cam.pin_d7 = 16;
  cam.pin_vsync = 6;
  cam.pin_href = 7;
  cam.pin_pclk = 13;
  cam.xclk_freq_hz = 20000000;
  cam.pixel_format = PIXFORMAT_RGB565;
  cam.frame_size = FRAMESIZE_QVGA;
  cam.fb_location = CAMERA_FB_IN_PSRAM;
  cam.fb_count = 1;
  ESP_ERROR_CHECK(esp_camera_init(&cam));
  initIR();
  initPhotoCard();
  // Windows получает описание диска только после проверки карты и файловой системы.
  USB.productName("ESP32 Camera Photos");
  bool usbStarted = USB.begin();
  usbReady = usbReady && usbStarted;
  initPhotoWifi();
  photoRequests = xQueueCreate(8, sizeof(uint8_t));
  if (photoRequests) buttonSampler.attach_ms(5, sampleBootButton);
}

void loop() {
  if (photoWifiReady && !usbRefreshPending) photoWeb.handleClient();
  if (cameraSerial.available() && cameraSerial.read() == '?') {
    cameraSerial.printf("AP=%s IP=%s SD=%s CLIENTS=%u RESET=%d HTTP_BYTES=%u\n", photoWifiReady ? "ESP32-Camera" : "OFF",
                        WiFi.softAPIP().toString().c_str(), cardReady ? "OK" : "ERROR",
                        WiFi.softAPgetStationNum(), (int) esp_reset_reason(), (unsigned) lastPhotoBytesSent);
  }
  // Даём Windows время снять старое подключение. Перезапуск после
  // отпускания BOOT заново поднимает USB с уже записанной фотографией.
  if (usbRefreshPending && digitalRead(BOOT_BUTTON) == HIGH &&
      millis() - usbDetachedAt >= 1200 && uxQueueMessagesWaiting(photoRequests) == 0) {
    ESP.restart();
  }
  camera_fb_t *frame = esp_camera_fb_get();
  if (!frame) return;
  uint8_t request;
  if (photoRequests && xQueueReceive(photoRequests, &request, 0) == pdTRUE) {
    photoNoticeColor = savePhoto(frame) ? 0x07E0 : 0xF800;
    photoNoticeAt = millis();
  }
  if (frame->width == 320 && frame->height == 240 && frame->len >= 320 * 240 * 2) {
    uint8_t displayRow[240 * 2];
    bool showNotice = photoNoticeColor != 0 && millis() - photoNoticeAt < 1000;
    SPI.beginTransaction(tftSPI);
    command(0x2C);
    // Переставляем строки и столбцы центрального квадрата для ориентации TFT.
    for (int y = 0; y < 240; y++) {
      const int sourceX = 40 + y;
      for (int x = 0; x < 240; x++) {
        const uint8_t *pixel = frame->buf + (x * 320 + sourceX) * 2;
        displayRow[x * 2] = pixel[0];
        displayRow[x * 2 + 1] = pixel[1];
      }
      if (showNotice && y >= 4 && y < 16) {
        for (int x = 224; x < 236; x++) {
          displayRow[x * 2] = photoNoticeColor >> 8;
          displayRow[x * 2 + 1] = photoNoticeColor & 0xFF;
        }
      }
      SPI.writeBytes(displayRow, sizeof(displayRow));
    }
    SPI.endTransaction();
  }
  esp_camera_fb_return(frame);
}
