#include <SoftwareSerial.h>
#include <avr/pgmspace.h>
#include <stdlib.h>
#include <string.h>

// ===================== ESP-01S Wi-Fi 設定 =====================
// A0 = Arduino RX，接 ESP-01S TX
// A1 = Arduino TX，經分壓後接 ESP-01S RX
SoftwareSerial esp(A0, A1);

const char AP_NAME[] = "ESP01_CAR";
const char AP_PASS[] = "12345678";

// true：Serial Monitor 會印出 ESP-01S 的 AT 回應與 HTTP request
const bool DEBUG_ESP = false;

// 動作時間由網頁傳入 ms 決定；避免誤傳太大數字讓車子長時間不停
const unsigned long MAX_MOVE_MS = 5000;

// ===================== 動作紀錄 =====================
// actionCount 只記錄真正送給馬達控制的動作。
// /status 不會加 1；車子重新開機後會從 0 重新開始。
unsigned long actionCount = 0;
char lastAction[16] = "none";
unsigned long lastActionMs = 0;

// ESP-01S 多連線模式下的連線 ID。
// v6 改成即使 +IPD 前綴被雜訊破壞，只要前面看過 0,CONNECT，就用這個 ID 回應。
char currentConnId[4] = "0";

// ===================== 馬達腳位設定 =====================
// 左前 LF：3、4
// 右前 RF：5、6
// 左後 LR：8、9
// 右後 RR：10、11
const int LF_IN1 = 3;
const int LF_IN2 = 4;
const int RF_IN1 = 5;
const int RF_IN2 = 6;
const int LR_IN1 = 8;
const int LR_IN2 = 9;
const int RR_IN1 = 10;
const int RR_IN2 = 11;

// ===================== HTTP 讀取 buffer =====================
char lineBuf[420];
unsigned int lineLen = 0;

enum MoveCommand {
  CMD_NONE,
  CMD_FORWARD,
  CMD_BACKWARD,
  CMD_LEFT,
  CMD_RIGHT,
  CMD_ROTLEFT,
  CMD_ROTRIGHT,
  CMD_STOP
};

enum RequestType {
  REQ_INVALID,
  REQ_STATUS,
  REQ_CMD
};

// ===================== setup =====================
void setup() {
  Serial.begin(9600);
  esp.begin(9600);

  pinMode(LF_IN1, OUTPUT);
  pinMode(LF_IN2, OUTPUT);
  pinMode(RF_IN1, OUTPUT);
  pinMode(RF_IN2, OUTPUT);
  pinMode(LR_IN1, OUTPUT);
  pinMode(LR_IN2, OUTPUT);
  pinMode(RR_IN1, OUTPUT);
  pinMode(RR_IN2, OUTPUT);

  stopAll();

  Serial.println(F("================================"));
  Serial.println(F("Mecanum Wi-Fi cmd+ms+count v7 starting"));
  Serial.println(F("APIs:"));
  Serial.println(F("  /cmd?action=<name>&ms=<time>"));
  Serial.println(F("  /status"));
  Serial.println(F("Example: /cmd?action=left&ms=500"));
  Serial.println(F("v7 Arduino API: same cmd/status protocol; frontend handles locked status polling"));
  Serial.println(F("Serial baud: 9600"));
  Serial.println(F("ESP-01S baud: 9600"));
  Serial.println(F("================================"));

  delay(3000);

  sendCommand(F("AT"), 2000);
  sendCommand(F("ATE0"), 1000);
  sendCommand(F("AT+CWMODE=2"), 3000);

  char apCmd[80];
  snprintf(apCmd, sizeof(apCmd), "AT+CWSAP=\"%s\",\"%s\",5,3", AP_NAME, AP_PASS);
  sendCommand(apCmd, 5000);

  sendCommand(F("AT+CIPMUX=1"), 3000);
  sendCommand(F("AT+CIPSERVER=1,80"), 3000);
  sendCommand(F("AT+CIPSTO=3"), 1000);
  sendCommand(F("AT+CIFSR"), 3000);

  Serial.println();
  Serial.println(F("Hotspot ready."));
  Serial.print(F("WiFi: "));
  Serial.println(AP_NAME);
  Serial.print(F("Password: "));
  Serial.println(AP_PASS);
  Serial.println(F("APIs:"));
  Serial.println(F("http://192.168.4.1/cmd?action=left&ms=500"));
  Serial.println(F("http://192.168.4.1/status"));
  Serial.print(F("Max move time: "));
  Serial.print(MAX_MOVE_MS);
  Serial.println(F(" ms"));
  Serial.println(F("================================"));
}

// ===================== loop =====================
void loop() {
  readESP();
}

// ===================== ESP 接收 =====================
void readESP() {
  while (esp.available()) {
    char c = esp.read();

    if (DEBUG_ESP) {
      Serial.write(c);
    }

    // 累積到換行。若一行太長，保留前面內容直到換行後清空。
    if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }

    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      handleEspLine(lineBuf);
      lineLen = 0;
    }
  }
}

void handleEspLine(const char* line) {
  rememberConnIdFromConnect(line);
  rememberConnIdFromIPD(line);

  // v7 重點：不再要求這一行一定要有完整 +IPD。
  // 只要看到 GET，就嘗試解析 HTTP request。
  if (strstr(line, "GET ") != NULL) {
    handleRequestLine(line);
  }
}

// ===================== ESP AT 指令 =====================
void sendCommand(const __FlashStringHelper* cmd, unsigned long timeout) {
  if (DEBUG_ESP) {
    Serial.print(F(">> "));
    Serial.println(cmd);
  }

  esp.println(cmd);
  readESPResponse(timeout);
  Serial.println();
}

void sendCommand(const char* cmd, unsigned long timeout) {
  if (DEBUG_ESP) {
    Serial.print(F(">> "));
    Serial.println(cmd);
  }

  esp.println(cmd);
  readESPResponse(timeout);
  Serial.println();
}

void readESPResponse(unsigned long timeout) {
  unsigned long start = millis();

  while (millis() - start < timeout) {
    while (esp.available()) {
      char c = esp.read();

      if (DEBUG_ESP) {
        Serial.write(c);
      }
    }
  }
}

bool waitForToken(const char* token, unsigned long timeout) {
  byte matched = 0;
  byte tokenLen = strlen(token);
  unsigned long start = millis();

  while (millis() - start < timeout) {
    while (esp.available()) {
      char c = esp.read();

      if (DEBUG_ESP) {
        Serial.write(c);
      }

      if (c == token[matched]) {
        matched++;

        if (matched >= tokenLen) {
          return true;
        }
      } else {
        matched = (c == token[0]) ? 1 : 0;
      }
    }
  }

  return false;
}

void drainHttpHeaders(unsigned long timeout) {
  const char endMark[] = "\r\n\r\n";
  byte matched = 0;
  unsigned long start = millis();

  while (millis() - start < timeout) {
    while (esp.available()) {
      char c = esp.read();

      if (DEBUG_ESP) {
        Serial.write(c);
      }

      if (c == endMark[matched]) {
        matched++;

        if (matched >= 4) {
          return;
        }
      } else {
        matched = (c == endMark[0]) ? 1 : 0;
      }

      start = millis();
    }
  }
}

// ===================== 連線 ID 記錄 =====================
void rememberConnIdFromConnect(const char* line) {
  // ESP 多連線事件通常長這樣：0,CONNECT
  const char* p = line;
  while (*p != '\0') {
    if (p[0] >= '0' && p[0] <= '4' && p[1] == ',' && strstr(p, ",CONNECT") != NULL) {
      currentConnId[0] = p[0];
      currentConnId[1] = '\0';
      Serial.print(F("Remember connection id from CONNECT: "));
      Serial.println(currentConnId);
      return;
    }
    p++;
  }
}

void rememberConnIdFromIPD(const char* line) {
  char id[4];
  if (parseConnIdFromIPD(line, id, sizeof(id))) {
    strncpy(currentConnId, id, sizeof(currentConnId) - 1);
    currentConnId[sizeof(currentConnId) - 1] = '\0';
    Serial.print(F("Remember connection id from IPD: "));
    Serial.println(currentConnId);
  }
}

bool parseConnIdFromIPD(const char* data, char* connId, byte connIdSize) {
  const char* p = strstr(data, "+IPD,");
  if (p == NULL) return false;

  p += 5;

  const char* comma = strchr(p, ',');
  if (comma == NULL) return false;

  byte idLen = comma - p;
  if (idLen == 0 || idLen >= connIdSize) return false;

  strncpy(connId, p, idLen);
  connId[idLen] = '\0';
  return true;
}

// ===================== HTTP request 處理 =====================
void handleRequestLine(const char* data) {
  char connId[4] = "";
  char action[16] = "";
  unsigned long moveMs = 0;
  RequestType requestType = REQ_INVALID;

  if (!parseConnIdFromIPD(data, connId, sizeof(connId))) {
    // v7：若 +IPD 前綴變亂碼，就使用最近一次 CONNECT 的 ID。
    strncpy(connId, currentConnId, sizeof(connId) - 1);
    connId[sizeof(connId) - 1] = '\0';
  }

  bool validRequest = parseHttpRequest(data, &requestType, action, sizeof(action), &moveMs);

  Serial.println();
  Serial.println(F("----- HTTP request detected -----"));
  Serial.print(F("Using connId: "));
  Serial.println(connId);

  Serial.print(F("Request type: "));
  if (!validRequest) {
    Serial.println(F("invalid"));
  } else if (requestType == REQ_STATUS) {
    Serial.println(F("status"));
  } else if (requestType == REQ_CMD) {
    Serial.println(F("cmd"));
  }

  Serial.print(F("Parsed action: "));
  Serial.println((validRequest && requestType == REQ_CMD) ? action : "none");
  Serial.print(F("Parsed ms: "));
  Serial.println(moveMs);

  // 先讀完 HTTP headers，避免後續 AT+CIPSEND 時跟 header 資料混在一起。
  drainHttpHeaders(500);

  if (!validRequest) {
    sendErrorResponse(connId, "bad_request");
    return;
  }

  if (requestType == REQ_STATUS) {
    sendStatusResponse(connId);
    return;
  }

  MoveCommand cmd = actionToCommand(action);
  if (cmd == CMD_NONE) {
    sendErrorResponse(connId, "unknown_action");
    return;
  }

  if (moveMs > MAX_MOVE_MS) {
    moveMs = MAX_MOVE_MS;
  }

  Serial.print(F("Command: "));
  Serial.print(action);
  Serial.print(F(", ms: "));
  Serial.println(moveMs);

  // 1. 先更新狀態計數
  actionCount++;
  copyActionName(lastAction, sizeof(lastAction), action);
  lastActionMs = moveMs;

  Serial.print(F("Action count: "));
  Serial.println(actionCount);

  // 2. 趁馬達還沒轉、電壓最穩的時候，先回傳 OK 給網頁
  sendOkResponse(connId, action, moveMs);

  // 3. 稍微等待 50 毫秒，讓 ESP-01S 有足夠時間把 HTTP 封包確實發射出去
  delay(50);

  // 4. 最後才去驅動馬達並阻塞 (delay)
  executeCommandAndWait(cmd, moveMs);
}

bool parseHttpRequest(const char* data, RequestType* requestType, char* action, byte actionSize, unsigned long* moveMs) {
  const char* getPos = strstr(data, "GET ");
  if (getPos == NULL) return false;

  getPos += 4;

  const char* urlEnd = strchr(getPos, ' ');
  if (urlEnd == NULL) return false;

  char url[150];
  unsigned int urlLen = urlEnd - getPos;
  if (urlLen >= sizeof(url)) return false;

  strncpy(url, getPos, urlLen);
  url[urlLen] = '\0';

  char* query = strchr(url, '?');
  if (query != NULL) {
    *query = '\0';
    query++;
  }

  if (strcmp(url, "/status") == 0) {
    *requestType = REQ_STATUS;
    return true;
  }

  if (strcmp(url, "/cmd") != 0) {
    return false;
  }

  if (query == NULL) {
    return false;
  }

  char msText[12] = "";

  if (!getQueryParam(query, "action", action, actionSize)) return false;
  if (!getQueryParam(query, "ms", msText, sizeof(msText))) return false;
  if (!parseUnsignedMs(msText, moveMs)) return false;

  *requestType = REQ_CMD;
  return true;
}

bool getQueryParam(const char* query, const char* key, char* out, byte outSize) {
  byte keyLen = strlen(key);
  const char* p = query;

  while (p != NULL && *p != '\0') {
    if (strncmp(p, key, keyLen) == 0 && p[keyLen] == '=') {
      const char* valueStart = p + keyLen + 1;
      const char* valueEnd = strchr(valueStart, '&');
      if (valueEnd == NULL) {
        valueEnd = valueStart + strlen(valueStart);
      }

      byte valueLen = valueEnd - valueStart;
      if (valueLen == 0 || valueLen >= outSize) return false;

      strncpy(out, valueStart, valueLen);
      out[valueLen] = '\0';
      return true;
    }

    p = strchr(p, '&');
    if (p != NULL) {
      p++;
    }
  }

  return false;
}

bool parseUnsignedMs(const char* text, unsigned long* value) {
  if (text[0] == '\0') return false;

  for (byte i = 0; text[i] != '\0'; i++) {
    if (text[i] < '0' || text[i] > '9') {
      return false;
    }
  }

  *value = strtoul(text, NULL, 10);
  return true;
}

MoveCommand actionToCommand(const char* action) {
  if (strcmp(action, "forward") == 0) return CMD_FORWARD;
  if (strcmp(action, "backward") == 0) return CMD_BACKWARD;
  if (strcmp(action, "left") == 0) return CMD_LEFT;
  if (strcmp(action, "right") == 0) return CMD_RIGHT;
  if (strcmp(action, "rotleft") == 0) return CMD_ROTLEFT;
  if (strcmp(action, "rotright") == 0) return CMD_ROTRIGHT;
  if (strcmp(action, "stop") == 0) return CMD_STOP;

  return CMD_NONE;
}

void executeCommandAndWait(MoveCommand cmd, unsigned long moveMs) {
  switch (cmd) {
    case CMD_FORWARD:
      moveForward();
      delay(moveMs);
      stopAll();
      break;

    case CMD_BACKWARD:
      moveBackward();
      delay(moveMs);
      stopAll();
      break;

    case CMD_LEFT:
      moveLeft();
      delay(moveMs);
      stopAll();
      break;

    case CMD_RIGHT:
      moveRight();
      delay(moveMs);
      stopAll();
      break;

    case CMD_ROTLEFT:
      rotateLeft();
      delay(moveMs);
      stopAll();
      break;

    case CMD_ROTRIGHT:
      rotateRight();
      delay(moveMs);
      stopAll();
      break;

    case CMD_STOP:
      stopAll();
      break;

    case CMD_NONE:
    default:
      break;
  }

  Serial.println(F("Command executed -> OK"));
}

void copyActionName(char* dest, byte destSize, const char* src) {
  strncpy(dest, src, destSize - 1);
  dest[destSize - 1] = '\0';
}

void sendOkResponse(const char* connId, const char* action, unsigned long moveMs) {
  char body[90];
  snprintf(body, sizeof(body), "OK action=%s ms=%lu count=%lu\n", action, moveMs, actionCount);
  sendTextResponse(connId, "200 OK", body);
}

void sendStatusResponse(const char* connId) {
  char body[120];
  snprintf(
    body,
    sizeof(body),
    "OK count=%lu last_action=%s last_ms=%lu max_ms=%lu\n",
    actionCount,
    lastAction,
    lastActionMs,
    MAX_MOVE_MS
  );
  sendTextResponse(connId, "200 OK", body);
}

void sendErrorResponse(const char* connId, const char* errorName) {
  char body[80];
  snprintf(body, sizeof(body), "ERR %s count=%lu\n", errorName, actionCount);
  sendTextResponse(connId, "400 Bad Request", body);
}

void sendTextResponse(const char* connId, const char* status, const char* body) {
  char response[300];
  unsigned int bodyLen = strlen(body);

  int len = snprintf(
    response,
    sizeof(response),
    "HTTP/1.1 %s\r\n"
    "Content-Type: text/plain\r\n"
    "Access-Control-Allow-Origin: *\r\n"
    "Connection: close\r\n"
    "Cache-Control: no-store\r\n"
    "Content-Length: %u\r\n"
    "\r\n"
    "%s",
    status,
    bodyLen,
    body
  );

  if (len <= 0 || len >= (int)sizeof(response)) {
    Serial.println(F("Response buffer too small"));
    closeConnection(connId);
    return;
  }

  sendRamResponse(connId, response, (unsigned int)len);
}

void sendRamResponse(const char* connId, const char* response, unsigned int len) {
  Serial.print(F(">> Response bytes: "));
  Serial.println(len);

  Serial.print(F(">> AT+CIPSEND="));
  Serial.print(connId);
  Serial.print(F(","));
  Serial.println(len);

  esp.print(F("AT+CIPSEND="));
  esp.print(connId);
  esp.print(F(","));
  esp.println(len);

  if (!waitForToken(">", 3000)) {
    Serial.println(F("CIPSEND failed: no > prompt"));
    closeConnection(connId);
    return;
  }

  esp.write((const uint8_t*)response, len);

  if (!waitForToken("SEND OK", 5000)) {
    Serial.println(F("Send failed: no SEND OK"));
  }

  closeConnection(connId);
}

void closeConnection(const char* connId) {
  Serial.print(F(">> AT+CIPCLOSE="));
  Serial.println(connId);

  esp.print(F("AT+CIPCLOSE="));
  esp.println(connId);

  readESPResponse(600);
  Serial.println();
}

// ===================== 馬達控制 =====================
// direction = 1  正轉
// direction = -1 反轉
// direction = 0  停止
void setMotor(int in1, int in2, int direction) {
  if (direction > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else if (direction < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
}

void setLF(int direction) {
  setMotor(LF_IN1, LF_IN2, direction);
}

void setRF(int direction) {
  setMotor(RF_IN1, RF_IN2, direction);
}

void setLR(int direction) {
  setMotor(LR_IN1, LR_IN2, direction);
}

void setRR(int direction) {
  setMotor(RR_IN1, RR_IN2, direction);
}

void stopAll() {
  setLF(0);
  setRF(0);
  setLR(0);
  setRR(0);
}

// 前進：四輪同向
void moveForward() {
  setLF(1);
  setRF(1);
  setLR(1);
  setRR(1);
}

// 後退：四輪反向
void moveBackward() {
  setLF(-1);
  setRF(-1);
  setLR(-1);
  setRR(-1);
}

// 左移：左前反轉、右前正轉、左後正轉、右後反轉
void moveLeft() {
  setLF(-1);
  setRF(1);
  setLR(1);
  setRR(-1);
}

// 右移：左前正轉、右前反轉、左後反轉、右後正轉
void moveRight() {
  setLF(1);
  setRF(-1);
  setLR(-1);
  setRR(1);
}

// 左旋：左側輪反轉、右側輪正轉
void rotateLeft() {
  setLF(-1);
  setRF(1);
  setLR(-1);
  setRR(1);
}

// 右旋：左側輪正轉、右側輪反轉
void rotateRight() {
  setLF(1);
  setRF(-1);
  setLR(1);
  setRR(-1);
}
