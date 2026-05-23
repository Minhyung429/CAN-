/* =============================================================
 *  EZkontrol 모터컨트롤러 CAN 데이터 수신기 (METER 모드)
 *  - 출력 토글 버전 (HUMAN / JSON)
 *  - AI 교차검수 반영 수정본 (rev2)
 * -------------------------------------------------------------
 *  대상      : EZkontrol MCU (GoldenMotor) - CAN 프로토콜 "1" (METER, 250Kbps)
 *  하드웨어  : 아두이노 UNO/Nano + MCP2515 CAN 모듈
 *  동작      : MCU가 100ms마다 방송하는 Message I/II 를 수신 -> 파싱 -> 출력
 *
 *  ※ 모터컨트롤러 앱에서 CAN communication protocol = 1 로 설정해야 함
 *
 *  [rev2 변경 — AI 교차검수 반영]
 *   - [MAJOR] Msg1/Msg2 짝맞춤 개선:
 *     기존엔 Msg1 수신 즉시 (이전 사이클의 Msg2 데이터와 함께) 출력해
 *     항상 한 사이클 어긋난 Msg2 값이 섞였음. 이제 Msg1 수신 시각을
 *     기록하고, Msg2 가 짝맞춤 시간 창(MOTOR_PAIR_WINDOW_MS) 안에
 *     도착했을 때만 한 쌍으로 보고 출력. 어긋난 쌍은 폐기.
 *
 *  배선 (MCP2515 모듈 -> 아두이노 UNO 기준)
 *    VCC -> 5V      GND -> GND
 *    CS  -> D10     SO  -> D12 (MISO)
 *    SI  -> D11(MOSI)  SCK -> D13
 *    CAN_H/CAN_L -> 모터컨트롤러 CN2-10(Yellow)/CN2-21(Green)
 * ============================================================= */

#include <SPI.h>
#include <mcp_can.h>          // 라이브러리: "mcp_can" by Cory J. Fowler

// ===================== 출력 모드 설정 =====================
//  실습 단계에서는 OUTPUT_HUMAN, 웹 대시보드 연동 시 OUTPUT_JSON.
//    OUTPUT_HUMAN : 시리얼 모니터에서 사람이 읽는 텍스트
//    OUTPUT_JSON  : 웹페이지가 파싱하는 JSON 한 줄
//  ※ 출력 규칙: '#' 시작 = 진단 메시지(웹 무시), '{' 시작 = 데이터
#define OUTPUT_HUMAN  0
#define OUTPUT_JSON   1

#define OUTPUT_MODE   OUTPUT_HUMAN   // ★ 이 줄만 바꾸면 출력 형식 전환
// =========================================================

// ===================== 사용자 설정 =====================
#define CAN_CS_PIN     10            // MCP2515 CS 핀
#define CAN_CRYSTAL    MCP_8MHZ      // ★모듈 크리스털 확인! 보통 8MHz, 일부 16MHz
#define CAN_BAUDRATE   CAN_250KBPS   // METER 모드는 250Kbps 고정
#define RX_TIMEOUT_MS  500           // 이 시간 동안 수신 없으면 "연결 끊김" 판단

// HUMAN 모드에서 출력이 너무 빨리 스크롤되지 않도록 출력 주기 제한 (ms)
//  (JSON 모드는 웹의 최대 갱신률을 위해 매 프레임 출력)
#define HUMAN_PRINT_INTERVAL_MS  500

// 모터 Msg1/Msg2 짝맞춤 허용 시간 창 (ms).
//  한 방송 사이클(100ms) 안의 Msg1·Msg2만 한 쌍으로 인정.
//  Msg1 수신 후 이 시간을 넘겨 Msg2가 오면 '다른 사이클'로 보고 폐기.
#define MOTOR_PAIR_WINDOW_MS  120

// 속도(Speed) 해상도: 데이터시트 표기 모순 대응 (실제 값과 안 맞으면 0.1f)
#define SPEED_RESOLUTION  1.0f
// =======================================================

MCP_CAN CAN(CAN_CS_PIN);

// EZkontrol METER 프로토콜 메시지 ID (29비트 확장 프레임)
const unsigned long ID_MSG1 = 0x180117EF;  // Bus전압, Bus전류, Phase전류, 속도
const unsigned long ID_MSG2 = 0x180217EF;  // 컨트롤러/모터 온도, 상태, 에러 비트

// 수신/파싱된 차량 데이터를 모아두는 구조체
struct VehicleData {
  float    busVoltage;     // 버스 전압 [V]
  float    busCurrent;     // 버스 전류 [A]
  float    phaseCurrent;   // 상 전류 [A]
  float    speed;          // 회전 속도 [rpm]
  int      controllerTemp; // 컨트롤러 온도 [°C]
  int      motorTemp;      // 모터 온도 [°C]
  int      accelerator;    // 가속페달 개도 [%]
  uint8_t  gear;           // 기어 (0:N/A 1:R 2:N 3:D1 4:D2 5:D3 6:S 7:P)
  bool     brake;          // 브레이크 (0:해제 1:작동)
  uint8_t  opMode;         // 운전 모드 (2:Cruise 3:EBS 4:Hold)
  bool     dcContactor;    // DC 컨택터 (0:OFF 1:ON)
  uint8_t  errByte4;       // 에러 비트군 4
  uint8_t  errByte5;       // 에러 비트군 5
  uint8_t  errByte6;       // 에러 비트군 6
  uint8_t  lifeSignal;     // 라이프 시그널 (통신 살아있음 확인용)
} vd;

unsigned long lastRxTime  = 0;       // 마지막 수신 시각 (연결 끊김 감지용)
bool          msg1Ready   = false;   // Msg1 수신됨
unsigned long msg1Time    = 0;       // Msg1 수신 시각 (짝맞춤 창 판정용)

// -------------------------------------------------------------
// little-endian 2바이트를 부호 없는 16비트 정수로 합치는 함수
//  buf[start]가 하위 바이트, buf[start+1]이 상위 바이트
// -------------------------------------------------------------
uint16_t readLE16(uint8_t *buf, uint8_t start) {
  return (uint16_t)buf[start] | ((uint16_t)buf[start + 1] << 8);
}

// -------------------------------------------------------------
// Message I 파싱 (ID 0x180117EF)
//  변환식: 물리량 = 원시값 * 해상도 + 오프셋  (ADC 변환식과 동일)
// -------------------------------------------------------------
void parseMessage1(uint8_t *buf) {
  vd.busVoltage   = readLE16(buf, 0) * 0.1f;                  // 0.1V/bit
  vd.busCurrent   = readLE16(buf, 2) * 0.1f + (-3200.0f);     // 0.1A/bit, offset -3200
  vd.phaseCurrent = readLE16(buf, 4) * 0.1f + (-3200.0f);     // 0.1A/bit, offset -3200
  vd.speed        = readLE16(buf, 6) * SPEED_RESOLUTION + (-32000.0f);
}

// -------------------------------------------------------------
// Message II 파싱 (ID 0x180217EF)
// -------------------------------------------------------------
void parseMessage2(uint8_t *buf) {
  vd.controllerTemp = (int)buf[0] - 40;   // 1°C/bit, offset -40
  vd.motorTemp      = (int)buf[1] - 40;   // 1°C/bit, offset -40
  vd.accelerator    = buf[2];             // 1%/bit

  vd.gear        =  buf[3]       & 0x07;  // bit 2-0
  vd.brake       = (buf[3] >> 3) & 0x01;  // bit 3
  vd.opMode      = (buf[3] >> 4) & 0x07;  // bit 6-4
  vd.dcContactor = (buf[3] >> 7) & 0x01;  // bit 7

  vd.errByte4 = buf[4];
  vd.errByte5 = buf[5];
  vd.errByte6 = buf[6];

  vd.lifeSignal = (buf[7] >> 4) & 0x0F;
}

// -------------------------------------------------------------
// [JSON 출력] 웹페이지가 파싱하는 한 줄
//  "t":"M" -> 모터 데이터임을 표시 (BMS 와 구분, 웹에서 통일된 처리)
// -------------------------------------------------------------
void printJson() {
  Serial.print(F("{\"t\":\"M\""));
  Serial.print(F(",\"busV\":"));   Serial.print(vd.busVoltage, 1);
  Serial.print(F(",\"busA\":"));   Serial.print(vd.busCurrent, 1);
  Serial.print(F(",\"phaseA\":")); Serial.print(vd.phaseCurrent, 1);
  Serial.print(F(",\"rpm\":"));    Serial.print(vd.speed, 0);
  Serial.print(F(",\"ctrlT\":"));  Serial.print(vd.controllerTemp);
  Serial.print(F(",\"motorT\":")); Serial.print(vd.motorTemp);
  Serial.print(F(",\"accel\":"));  Serial.print(vd.accelerator);
  Serial.print(F(",\"gear\":"));   Serial.print(vd.gear);
  Serial.print(F(",\"brake\":"));  Serial.print(vd.brake ? 1 : 0);
  Serial.print(F(",\"err4\":"));   Serial.print(vd.errByte4);
  Serial.print(F(",\"err5\":"));   Serial.print(vd.errByte5);
  Serial.print(F(",\"err6\":"));   Serial.print(vd.errByte6);
  Serial.print(F(",\"life\":"));   Serial.print(vd.lifeSignal);
  Serial.println(F("}"));
}

// -------------------------------------------------------------
// [HUMAN 출력] 시리얼 모니터에서 사람이 읽는 텍스트 블록
// -------------------------------------------------------------
void printHuman() {
  const char* gearNames[] = {"N/A", "R", "N", "D1", "D2", "D3", "S", "P"};

  Serial.println(F("----- [모터컨트롤러] ----------------"));
  Serial.print(F("Bus 전압    : ")); Serial.print(vd.busVoltage, 1);  Serial.println(F(" V"));
  Serial.print(F("Bus 전류    : ")); Serial.print(vd.busCurrent, 1);  Serial.println(F(" A"));
  Serial.print(F("Phase 전류  : ")); Serial.print(vd.phaseCurrent, 1);Serial.println(F(" A"));
  Serial.print(F("속도        : ")); Serial.print(vd.speed, 0);       Serial.println(F(" rpm"));
  Serial.print(F("컨트롤러 온도: ")); Serial.print(vd.controllerTemp); Serial.println(F(" C"));
  Serial.print(F("모터 온도   : ")); Serial.print(vd.motorTemp);      Serial.println(F(" C"));
  Serial.print(F("가속페달    : ")); Serial.print(vd.accelerator);    Serial.println(F(" %"));
  Serial.print(F("기어        : ")); Serial.println(gearNames[vd.gear & 0x07]);
  Serial.print(F("브레이크    : ")); Serial.println(vd.brake ? F("작동") : F("해제"));
  Serial.print(F("DC 컨택터   : ")); Serial.println(vd.dcContactor ? F("ON") : F("OFF"));
  Serial.print(F("에러 4/5/6  : "));
  Serial.print(vd.errByte4); Serial.print('/');
  Serial.print(vd.errByte5); Serial.print('/');
  Serial.println(vd.errByte6);
  Serial.print(F("Life 시그널 : ")); Serial.println(vd.lifeSignal);
  Serial.println();
}

// -------------------------------------------------------------
// 출력 디스패처 : OUTPUT_MODE 에 따라 형식 결정
//  - JSON  : 매 프레임 출력 (웹 최대 갱신률)
//  - HUMAN : HUMAN_PRINT_INTERVAL_MS 마다 출력 (모니터 가독성)
// -------------------------------------------------------------
void emitData() {
#if OUTPUT_MODE == OUTPUT_JSON
  printJson();
#else
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= HUMAN_PRINT_INTERVAL_MS) {
    printHuman();
    lastPrint = millis();
  }
#endif
}

// -------------------------------------------------------------
// 연결 끊김 알림 (모드별 형식)
// -------------------------------------------------------------
void emitDisconnected() {
#if OUTPUT_MODE == OUTPUT_JSON
  Serial.println(F("{\"t\":\"M\",\"status\":\"disconnected\"}"));
#else
  Serial.println(F("# [모터] 연결 끊김 - 수신 없음 (배선/프로토콜 설정 확인)"));
#endif
}

// =============================================================
void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }

  Serial.println(F("# EZkontrol CAN 수신기 rev2 시작..."));

  // MCP2515 초기화: (필터모드, 비트레이트, 크리스털주파수)
  if (CAN.begin(MCP_ANY, CAN_BAUDRATE, CAN_CRYSTAL) == CAN_OK) {
    Serial.println(F("# MCP2515 초기화 성공 (250Kbps)"));
  } else {
    Serial.println(F("# [오류] MCP2515 초기화 실패 - 배선/크리스털 설정 확인"));
    while (1) { ; }
  }

  // NORMAL 모드: MCP2515 가 하드웨어로 자동 ACK -> 안전하게 데이터 수신
  CAN.setMode(MCP_NORMAL);
  Serial.println(F("# NORMAL 모드 - 수신 대기 중"));

  lastRxTime = millis();
}

// =============================================================
void loop() {
  unsigned long rxId;
  uint8_t len = 0;
  uint8_t rxBuf[8];

  if (CAN.checkReceive() == CAN_MSGAVAIL) {
    CAN.readMsgBuf(&rxId, &len, rxBuf);

    // 확장 프레임 최상위 비트 마스킹으로 실제 ID 추출
    unsigned long id = rxId & 0x1FFFFFFF;

    if (id == ID_MSG1) {
      parseMessage1(rxBuf);
      msg1Ready  = true;
      msg1Time   = millis();       // [rev2] 짝맞춤 창 판정용 타임스탬프
      lastRxTime = millis();
    }
    else if (id == ID_MSG2) {
      parseMessage2(rxBuf);
      lastRxTime = millis();
      // [rev2] Msg1 이 '같은 사이클'(window 이내)에 들어온 경우에만 출력.
      //  Msg2 가 늦거나 Msg1 이 유실돼 시간차가 크면 폐기 -> 사이클 혼선 방지.
      if (msg1Ready && (millis() - msg1Time <= MOTOR_PAIR_WINDOW_MS)) {
        emitData();
      }
      msg1Ready = false;           // 이 Msg1 은 짝지었거나 폐기됨 -> 소비
    }
  }

  // 연결 끊김 감지: RX_TIMEOUT_MS 동안 한 프레임도 못 받으면 경고
  if (millis() - lastRxTime > RX_TIMEOUT_MS) {
    emitDisconnected();
    lastRxTime = millis();         // 경고 도배 방지
  }
}
