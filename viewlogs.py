import socket
import base64
import json
import re
import cv2
import numpy as np

ESP_IP = "192.168.0.149"
PORT = 4242

s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
s.connect((ESP_IP, PORT))
print("Connected to ESP32-CAM Socket!")

# Send target command
target = input("your target:")
s.sendall(f"{target}\n".encode('utf-8'))

buffer = ""

while True:
    data = s.recv(4096).decode('utf-8', errors='ignore')
    if not data:
        break
    
    buffer += data

    if "--- DEBUG FRAME END ---" in buffer:
        try:
            # Extract Base64 Image
            b64_part = buffer.split("--- DEBUG FRAME START ---")[1].split("--- GEMINI RAW RESPONSE ---")[0].strip()
            
            # Extract Raw Gemini JSON
            raw_gemini = buffer.split("--- GEMINI RAW RESPONSE ---")[1].split("--- DEBUG FRAME END ---")[0].strip()
            
            # Decode JPEG Frame
            img_data = base64.b64decode(b64_part)
            np_arr = np.frombuffer(img_data, np.uint8)
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

            print("\n=== RAW GEMINI RESPONSE ===")
            print(raw_gemini)

            # Extract Bounding Boxes
            parsed = json.loads(raw_gemini)
            text_part = parsed['candidates'][0]['content']['parts'][0]['text']
            match = re.search(r'\{.*\}', text_part, re.DOTALL)
            
            if match:
                det = json.loads(match.group(0))
                if det.get("found", False):
                    h, w, _ = frame.shape
                    ymin = int((det["ymin"] / 1000.0) * h)
                    xmin = int((det["xmin"] / 1000.0) * w)
                    ymax = int((det["ymax"] / 1000.0) * h)
                    xmax = int((det["xmax"] / 1000.0) * w)

                    cv2.rectangle(frame, (xmin, ymin), (xmax, ymax), (0, 255, 0), 2)
                    cv2.putText(frame, f"Conf: {det.get('confidence', 0):.2f}", 
                                (xmin, max(ymin - 10, 15)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

            cv2.imshow("ESP32-CAM Telemetry", frame)
            cv2.waitKey(1)

        except Exception as e:
            print(f"Error parsing debug frame: {e}")

        # Reset buffer for next frame
        buffer = buffer.split("--- DEBUG FRAME END ---")[1]