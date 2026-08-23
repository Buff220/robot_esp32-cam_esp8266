#include "esp_bt.h" 
#include "esp_wifi.h"
#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include "mbedtls/base64.h"

// ============================================================
//  !! CONFIGURE THESE !!
// ============================================================
#define WIFI_SSID        "Katv1-5" //dang it
#define WIFI_PASSWORD    "25022007"

#define GEMINI_API_KEY   "AIzaSyCnJX3mVh1KvgFHfR6Th023psSo74W9eOA" // -->already revoked
#define GEMINI_MODEL     "gemini-3.5-flash-lite"

#define CONTROL_PORT     4242

// ============================================================
//  CALIBRATION
// ============================================================
#define CAM_W                   320     // QVGA
#define CAM_H                   240
#define PIXELS_PER_SEC_ROTATE   391.0f 
#define CENTER_TOLERANCE_PX     30
#define MAX_PULSE_MS            300
#define PULSE_PAUSE_MS          50
#define MIN_TURN_MS             30
#define ROTATE_SPEED            100    
#define FORWARD_SPEED           450
#define FORWARD_TIME_MS         1500
#define ROTATE_SCAN_MS          800
#define SETTLE_DELAY_MS         1115
#define CONFIDENCE_THRESHOLD    0.70f
#define MAX_ATTEMPTS            8
#define COMMAND_REPEAT          4
#define JPEG_QUALITY            20      

// ============================================================
//  CAMERA PINS — AI-Thinker ESP32-CAM
// ============================================================
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22

#define UART_TX_PIN     14
#define UART_RX_PIN     13

// ============================================================
//  GLOBALS & SOCKET MANAGERS
// ============================================================
WiFiServer        cmdServer(CONTROL_PORT);
WiFiClient        activeClient;

volatile bool     g_search_active  = false;
volatile bool     g_stop_requested = false;
String            g_status         = "Ready";

SemaphoreHandle_t g_status_mutex;
SemaphoreHandle_t g_motor_mutex;

void setStatus(const String& s) {
    xSemaphoreTake(g_status_mutex, portMAX_DELAY);
    g_status = s;
    if (activeClient && activeClient.connected()) {
        activeClient.println("[STATUS] " + s);
    }
    xSemaphoreGive(g_status_mutex);
}

// ============================================================
//  UART MOTOR CONTROL
// ============================================================
void sendMotorCmd(int s1, int s2) {
    if (xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(300)) != pdTRUE) return;

    char msg[24];
    snprintf(msg, sizeof(msg), "%dx%d\n", s1, s2);
    for (int i = 0; i < COMMAND_REPEAT; i++) {
        Serial2.print(msg);
        if (i < COMMAND_REPEAT - 1) vTaskDelay(pdMS_TO_TICKS(5));
    }
    xSemaphoreGive(g_motor_mutex);
}

void motorForward()   { sendMotorCmd(-FORWARD_SPEED, -FORWARD_SPEED); }
void motorTurnLeft()  { sendMotorCmd(-ROTATE_SPEED,   ROTATE_SPEED);  }
void motorTurnRight() { sendMotorCmd( ROTATE_SPEED,  -ROTATE_SPEED);  }
void motorStop()      { sendMotorCmd(0, 0); }

void executeTurn(int pixel_offset) {
    float turn_sec = fabsf((float)pixel_offset) / PIXELS_PER_SEC_ROTATE;
    int   turn_ms  = (int)(turn_sec * 1000.0f);

    int remaining = turn_ms;
    while (remaining > 0 && !g_stop_requested) {
        int pulse = min(remaining, MAX_PULSE_MS);
        if (pixel_offset < 0) motorTurnLeft();
        else                  motorTurnRight();
        vTaskDelay(pdMS_TO_TICKS(pulse));
        motorStop();
        remaining -= pulse;
        if (remaining > 0) vTaskDelay(pdMS_TO_TICKS(PULSE_PAUSE_MS));
    }
}

// ============================================================
//  CAMERA INIT (Inverted 180 Degrees)
// ============================================================
bool initCamera() {
    camera_config_t cfg = {};
    cfg.ledc_channel  = LEDC_CHANNEL_0;
    cfg.ledc_timer    = LEDC_TIMER_0;
    cfg.pin_d0 = Y2_GPIO_NUM;  cfg.pin_d1 = Y3_GPIO_NUM;
    cfg.pin_d2 = Y4_GPIO_NUM;  cfg.pin_d3 = Y5_GPIO_NUM;
    cfg.pin_d4 = Y6_GPIO_NUM;  cfg.pin_d5 = Y7_GPIO_NUM;
    cfg.pin_d6 = Y8_GPIO_NUM;  cfg.pin_d7 = Y9_GPIO_NUM;
    cfg.pin_xclk     = XCLK_GPIO_NUM;
    cfg.pin_pclk     = PCLK_GPIO_NUM;
    cfg.pin_vsync    = VSYNC_GPIO_NUM;
    cfg.pin_href     = HREF_GPIO_NUM;
    cfg.pin_sccb_sda = SIOD_GPIO_NUM;
    cfg.pin_sccb_scl = SIOC_GPIO_NUM;
    cfg.pin_pwdn     = PWDN_GPIO_NUM;
    cfg.pin_reset    = RESET_GPIO_NUM;
    cfg.xclk_freq_hz = 20000000;
    cfg.pixel_format = PIXFORMAT_JPEG;
    cfg.frame_size   = FRAMESIZE_QVGA;   // 320x240
    cfg.jpeg_quality = JPEG_QUALITY;
    cfg.fb_count     = 1;
    cfg.fb_location  = CAMERA_FB_IN_DRAM;  
    cfg.grab_mode    = CAMERA_GRAB_LATEST;

    if (esp_camera_init(&cfg) != ESP_OK) return false;

    // Flip camera hardware 180 degrees
    sensor_t * s = esp_camera_sensor_get();
    if (s != NULL) {
        s->set_hmirror(s, 1); 
        s->set_vflip(s, 1);   
    }
    return true;
}

camera_fb_t* getFreshFrame() {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) {
        esp_camera_fb_return(fb); 
    }
    return esp_camera_fb_get();  
}

// ============================================================
//  GEMINI VISION API CALL
// ============================================================
bool callGemini(const char* target, int* out_x, int* out_y) {

    camera_fb_t* fb = getFreshFrame();
    if (!fb || fb->len == 0) {
        if (fb) esp_camera_fb_return(fb);
        return false;
    }

    // Base64 Encoding
    size_t b64_size = ((fb->len + 2) / 3) * 4 + 4;
    char*  b64      = (char*)malloc(b64_size);
    if (!b64) {
        esp_camera_fb_return(fb);
        return false;
    }
    size_t b64_len = 0;
    if (mbedtls_base64_encode((uint8_t*)b64, b64_size, &b64_len,
                               fb->buf, fb->len) != 0) {
        esp_camera_fb_return(fb);
        free(b64);
        return false;
    }
    esp_camera_fb_return(fb); // Done with camera buffer

    // Stream base64 image over active socket if connected
    if (activeClient && activeClient.connected()) {
        activeClient.println("--- DEBUG FRAME START ---");
        activeClient.write((uint8_t*)b64, b64_len);
        activeClient.println();
    }

    String esc_target = "";
    for (size_t i = 0; target[i]; i++) {
        if (target[i] == '"')       esc_target += "\\\"";
        else if (target[i] == '\\') esc_target += "\\\\";
        else esc_target += target[i];
    }

    String prompt =
        "Examine this image carefully. Is there a \\\"" + esc_target + "\\\" visible? "
        "Reply with ONLY this JSON — no markdown, no explanation: "
        "{\\\"found\\\":true,\\\"confidence\\\":0.9,"
        "\\\"ymin\\\":300,\\\"xmin\\\":200,\\\"ymax\\\":700,\\\"xmax\\\":600} "
        "where ymin/xmin/ymax/xmax are 0-1000 normalised bounding-box coordinates. "
        "If NOT found or uncertain, reply: "
        "{\\\"found\\\":false,\\\"confidence\\\":0.0,"
        "\\\"ymin\\\":0,\\\"xmin\\\":0,\\\"ymax\\\":0,\\\"xmax\\\":0} "
        "Only set found=true with confidence>=0.75 when you are CERTAIN.";

    String body_prefix =
        "{\"contents\":[{\"parts\":["
        "{\"text\":\"" + prompt + "\"},"
        "{\"inline_data\":{\"mime_type\":\"image/jpeg\",\"data\":\"";
    String body_suffix =
        "\"}}]}],"
        "\"generationConfig\":{\"temperature\":0,\"maxOutputTokens\":180}}";

    int content_length = (int)(body_prefix.length() + b64_len + body_suffix.length());

    WiFiClientSecure https;
    https.setInsecure();        
    https.setTimeout(20000);

    if (!https.connect("generativelanguage.googleapis.com", 443)) {
        free(b64);
        return false;
    }

    String url = "/v1beta/models/" + String(GEMINI_MODEL) +
                 ":generateContent?key=" + String(GEMINI_API_KEY);

    https.print("POST "); https.print(url); https.println(" HTTP/1.0");
    https.println("Host: generativelanguage.googleapis.com");
    https.println("Content-Type: application/json");
    https.print("Content-Length: "); https.println(content_length);
    https.println("Connection: close");
    https.println();               

    https.print(body_prefix);
    const size_t CHUNK = 512;
    for (size_t off = 0; off < b64_len; off += CHUNK) {
        size_t n = min(CHUNK, b64_len - off);
        https.write((uint8_t*)(b64 + off), n);
    }
    https.print(body_suffix);
    free(b64);   

    // Skip Headers
    unsigned long deadline = millis() + 12000UL;
    while (https.connected() && millis() < deadline) {
        String line = https.readStringUntil('\n');
        if (line == "\r" || line.length() <= 1) break;   
    }

    // Fetch Full Response Body
    String body = "";
    deadline = millis() + 10000UL;
    while ((https.connected() || https.available()) && millis() < deadline) {
        while (https.available() && body.length() < 4096) {
            body += (char)https.read();
        }
        if (body.length() >= 4096) break;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    https.stop();

    // Stream full Gemini response back over TCP socket
    if (activeClient && activeClient.connected()) {
        activeClient.println("--- GEMINI RAW RESPONSE ---");
        activeClient.println(body);
        activeClient.println("--- DEBUG FRAME END ---");
    }

    // Parse Response
    StaticJsonDocument<48> filter;
    filter["candidates"][0]["content"]["parts"][0]["text"] = true;

    DynamicJsonDocument outerDoc(768);
    auto err = deserializeJson(outerDoc, body, DeserializationOption::Filter(filter));
    if (err) return false;

    const char* text_val = outerDoc["candidates"][0]["content"]["parts"][0]["text"];
    if (!text_val) return false;

    String inner_str(text_val);
    int fence = inner_str.indexOf("```");
    if (fence >= 0) {
        inner_str = inner_str.substring(inner_str.indexOf('{'),
                                        inner_str.lastIndexOf('}') + 1);
    }

    StaticJsonDocument<256> det;
    if (deserializeJson(det, inner_str) != DeserializationError::Ok) return false;

    bool  found = det["found"]      | false;
    float conf  = det["confidence"] | 0.0f;

    if (!found || conf < CONFIDENCE_THRESHOLD) return false;

    int ymin = det["ymin"] | 0;
    int xmin = det["xmin"] | 0;
    int ymax = det["ymax"] | 0;
    int xmax = det["xmax"] | 0;

    *out_x = (int)(((xmin + xmax) / 2.0f / 1000.0f) * CAM_W);
    *out_y = (int)(((ymin + ymax) / 2.0f / 1000.0f) * CAM_H);
    *out_x = constrain(*out_x, 0, CAM_W - 1);
    *out_y = constrain(*out_y, 0, CAM_H - 1);

    return true;
}

// ============================================================
//  SEARCH TASK (Core 0)
// ============================================================
void searchTask(void* pvParams) {
    String target = *(String*)pvParams;
    delete (String*)pvParams;

    g_stop_requested = false;
    bool target_reached = false;

    for (int attempt = 1;
         attempt <= MAX_ATTEMPTS && !g_stop_requested && !target_reached;
         attempt++) {

        setStatus("Attempt " + String(attempt) + "/" + String(MAX_ATTEMPTS) + ": settling camera...");
        vTaskDelay(pdMS_TO_TICKS(SETTLE_DELAY_MS));

        if (g_stop_requested) break;

        setStatus("Attempt " + String(attempt) + ": asking Gemini...");
        int x = 0, y = 0;
        bool detected = callGemini(target.c_str(), &x, &y);

        if (detected) {
            int offset = x - CAM_W / 2;

            if (abs(offset) > CENTER_TOLERANCE_PX) {
                setStatus("Aligning (pass 1)...");
                executeTurn(offset);
                if (g_stop_requested) break;

                vTaskDelay(pdMS_TO_TICKS(SETTLE_DELAY_MS));

                setStatus("Re-verifying target...");
                int x2 = 0, y2 = 0;
                if (callGemini(target.c_str(), &x2, &y2)) {
                    int offset2 = x2 - CAM_W / 2;
                    if (abs(offset2) > CENTER_TOLERANCE_PX) {
                        setStatus("Aligning (pass 2)...");
                        executeTurn(offset2);
                        vTaskDelay(pdMS_TO_TICKS(400));
                    }
                } else {
                    setStatus("Lost after turn — continuing scan...");
                    goto next_attempt;
                }
            }

            if (g_stop_requested) break;

            setStatus("TARGET FOUND — driving forward!");
            motorForward();
            vTaskDelay(pdMS_TO_TICKS(FORWARD_TIME_MS));
            motorStop();

            target_reached = true;
            setStatus("TARGET REACHED!");
        } else {
            next_attempt:
            if (attempt < MAX_ATTEMPTS && !g_stop_requested) {
                setStatus("Not found — rotating scan step...");
                int scan_rem = ROTATE_SCAN_MS;
                while (scan_rem > 0 && !g_stop_requested) {
                    int pulse = min(scan_rem, MAX_PULSE_MS);
                    motorTurnLeft();
                    vTaskDelay(pdMS_TO_TICKS(pulse));
                    motorStop();
                    scan_rem -= pulse;
                    if (scan_rem > 0) vTaskDelay(pdMS_TO_TICKS(PULSE_PAUSE_MS));
                }
                setStatus("Waiting after scan...");
                vTaskDelay(pdMS_TO_TICKS(2500));
            }
        }
    }

    motorStop();
    if (!target_reached && !g_stop_requested) {
        setStatus("Not found after " + String(MAX_ATTEMPTS) + " attempts");
    } else if (g_stop_requested) {
        setStatus("Stopped");
    }

    g_search_active = false;
    vTaskDelete(NULL);
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
    delay(500);
    g_status_mutex = xSemaphoreCreateMutex();
    g_motor_mutex  = xSemaphoreCreateMutex();

    btStop();
    esp_bt_controller_disable();

    Serial2.begin(115200, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

    if (!initCamera()) {
        for (;;) delay(1000);
    }

    for (int i = 0; i < 6; i++) {
        camera_fb_t* fb = esp_camera_fb_get();
        if (fb) esp_camera_fb_return(fb);
        delay(80);
    }

    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    int tries = 0;
    while (WiFi.status() != WL_CONNECTED && tries++ < 40) {
        delay(250);
    }
    if (WiFi.status() != WL_CONNECTED) {
        for (;;) delay(1000);
    }

    cmdServer.begin();
    cmdServer.setNoDelay(true);
}

// ============================================================
//  LOOP (Core 1)
// ============================================================
void loop() {
    if (!activeClient || !activeClient.connected()) {
        activeClient = cmdServer.available();
        if (activeClient) {
            activeClient.println("=================================");
            activeClient.println(" ESP32-CAM AI Robot Console Ready");
            activeClient.println(" Enter target object (e.g. 'cup')");
            activeClient.println(" Type 'stop' to cancel search    ");
            activeClient.println("=================================");
            activeClient.print("> ");
        }
    }

    if (activeClient && activeClient.connected() && activeClient.available()) {
        String line = activeClient.readStringUntil('\n');
        line.trim();

        if (line.length() > 0) {
            if (line.equalsIgnoreCase("stop")) {
                g_stop_requested = true;
                activeClient.println("[CMD] Stop command issued.");
            } else if (!g_search_active) {
                g_search_active = true;
                activeClient.println("[CMD] Starting search for: " + line);
                
                String* heap_t = new String(line);
                xTaskCreatePinnedToCore(
                    searchTask, "search",
                    14336, 
                    (void*)heap_t,
                    2, 
                    NULL,
                    0
                );
            } else {
                activeClient.println("[ERR] Search already active! Type 'stop' first.");
            }
            activeClient.print("> ");
        }
    }

    delay(10);
}
