/* =================================================================
 *  통합 CAN 수신기 : Daly BMS + EZkontrol 모터컨트롤러
 *  - 출력 토글 버전 (HUMAN / JSON)
 *  - AI 교차검수 반영 수정본 (rev2)
 * -----------------------------------------------------------------
 *  하나의 CAN 버스 + 하나의 아두이노 + 하나의 MCP2515 로
 *  BMS 와 모터컨트롤러 데이터를 동시에 수신하는 코드.
 *
 *  [통합 설계 요약]
 *   - 모터컨트롤러 : 100ms마다 스스로 방송 (수동 수신)
 *   - BMS          : 아두이노가 요청을 보내야 응답 (요청-응답)
 *   => BMS 폴링 중 delay() 동안 모터 프레임을 놓치는 문제를
 *      'CAN을 계속 폴링하는 함수(idleDelay)'로 해결.
 *
 *  [rev2 변경 — AI 교차검수 반영]
 *   (1) [CRITICAL] HUMAN 모드의 긴 BMS 출력이 시리얼 블로킹으로
 *       MCP2515 RX 버퍼(2칸)를 넘치게 하던 문제 수정:
 *       - pumpCAN() 은 더 이상 직접 출력하지 않음(수신·파싱만).
 *       - 모터 출력은 flushMotorOutput()으로 '안전한 시점'에만 수행.
 *       - 긴 출력 함수(printBMSHuman/Json) 중간중간 pumpCAN()으로
 *         하드웨어 버퍼를 비워줌.
 *   (2) [MAJOR] checkCANHealth(): checkError()는 단순 RX 오버플로우
 *       에도 에러를 반환 -> EFLG 레지스터의 BUS_OFF(TXBO) 비트만
 *       보고 재초기화하도록 변경. 재초기화 후 소프트 상태도 초기화.
 *   (3) [MAJOR] 모터 연결 끊김 감지를 pumpCAN() 최상단으로 이동
 *       -> idleDelay 끝에서만 검사하던 ~2초 지연 제거.
 *   (4) [MAJOR] 멀티프레임 완료 판정: 0x94 미수신(예상 프레임 수=0)
 *       시 부분 수신을 valid로 거짓 표시하던 것 -> stale 처리.
 *   (5) [MAJOR] 모터 Msg1/Msg2 짝맞춤에 타임스탬프 창(window) 추가
 *       -> 프레임 유실 시 다른 사이클 데이터가 섞이는 것 방지.
 *   (6) [MINOR] 불필요한 volatile 제거.
 *
 *  하드웨어 : 아두이노 UNO/Nano + MCP2515 CAN 모듈 1개
 *  라이브러리 : "mcp_can" by Cory J. Fowler
 *    ※ checkCANHealth()는 이 라이브러리의 getError() 함수를 사용함.
 * ================================================================= */

#include <SPI.h>
#include <mcp_can.h>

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
#define CAN_CS_PIN      10            // MCP2515 CS 핀
#define MCP_CRYSTAL     MCP_8MHZ      // ★모듈 크리스털 확인! 보통 8MHz, 일부 16MHz
#define CAN_BAUDRATE    CAN_250KBPS   // BMS·모터 둘 다 250Kbps

#define DEBUG_RAW_CAN   false         // true: 모든 원시 프레임 추가 출력

// HUMAN 모드에서 모터 출력 주기 제한 (ms). JSON 모드는 매 프레임 출력.
#define MOTOR_HUMAN_PRINT_MS   500

// 모터 Msg1/Msg2 짝맞춤 허용 시간 창 (ms).
//  한 방송 사이클(100ms) 안의 Msg1·Msg2만 한 쌍으로 인정.
//  Msg1 수신 후 이 시간을 넘겨 Msg2가 오면 '다른 사이클'로 보고 폐기.
#define MOTOR_PAIR_WINDOW_MS   120

// --- BMS 폴링 타이밍 (ms) ---
#define REQ_INTERVAL_MS        120
#define CYCLE_INTERVAL_MS     2000
#define RESPONSE_TIMEOUT_MS    400
#define MULTIFRAME_TIMEOUT_MS 1200
#define INTERFRAME_GAP_MS      400

// --- 모터컨트롤러 연결 끊김 감지 ---
#define MOTOR_RX_TIMEOUT_MS    500

// MCP2515 EFLG 레지스터의 BUS_OFF(TXBO) 비트 (MCP2515 데이터시트 기준 bit5).
//  RX 오버플로우(bit6/7)나 에러 경고(bit0~4)와 구분하기 위한 마스크.
#define MCP_EFLG_TXBO   0x20

// 속도 해상도 (모터 데이터시트 표기 모순 대응: 안 맞으면 0.1f)
#define SPEED_RESOLUTION  1.0f
// =======================================================

MCP_CAN CAN(CAN_CS_PIN);

/* =================================================================
 *  1. 모터컨트롤러 (EZkontrol METER 프로토콜) - 정의
 * ================================================================= */
const unsigned long ID_MOTOR_MSG1 = 0x180117EF;  // Bus전압/전류, Phase전류, 속도
const unsigned long ID_MOTOR_MSG2 = 0x180217EF;  // 컨트롤러/모터 온도, 상태, 에러

struct MotorData {
  float    busVoltage;
  float    busCurrent;
  float    phaseCurrent;
  float    speed;
  int      controllerTemp;
  int      motorTemp;
  int      accelerator;
  uint8_t  gear;
  bool     brake;
  uint8_t  opMode;
  bool     dcContactor;
  uint8_t  errByte4;
  uint8_t  errByte5;
  uint8_t  errByte6;
  uint8_t  lifeSignal;
} motor;

unsigned long lastMotorRx    = 0;       // 모터 마지막 수신 시각
bool          motorMsg1Ready = false;   // Msg1 수신됨
unsigned long motorMsg1Time  = 0;       // Msg1 수신 시각 (짝맞춤 창 판정용)
bool          motorPendingOutput = false;  // 출력 대기 중인 모터 데이터 있음

/* =================================================================
 *  2. BMS (Daly CAN 프로토콜) - 정의
 * ================================================================= */
#define DALY_BMS_ADDR   0x01
#define DALY_PC_ADDR    0x40
#define DALY_PRIO_BYTE  0x18

#define MAX_CELLS   48
#define MAX_TEMPS   24

#define MAKE_TX_ID(did) \
    (((uint32_t)DALY_PRIO_BYTE << 24) | ((uint32_t)(did) << 16) | \
     ((uint32_t)DALY_BMS_ADDR <<  8) |  (uint32_t)DALY_PC_ADDR)
#define MAKE_RX_ID(did) \
    (((uint32_t)DALY_PRIO_BYTE << 24) | ((uint32_t)(did) << 16) | \
     ((uint32_t)DALY_PC_ADDR  <<  8) |  (uint32_t)DALY_BMS_ADDR)

#define STRIP_EXT_BIT(id)   ((id) & 0x1FFFFFFFUL)

enum { IDX_90, IDX_91, IDX_92, IDX_93,
       IDX_94, IDX_95, IDX_96, IDX_98, NUM_DATA_IDS };

bool gDataValid[NUM_DATA_IDS] = { false };

struct BMS_Status {
  float    packVoltage;
  float    gatherVoltage;
  float    current;           // + 충전 / - 방전
  float    soc;
  uint16_t maxCellVoltage;    // mV
  uint8_t  maxCellNo;
  uint16_t minCellVoltage;    // mV
  uint8_t  minCellNo;
  int8_t   maxTemp;           // °C
  uint8_t  maxTempSensorNo;
  int8_t   minTemp;           // °C
  uint8_t  minTempSensorNo;
  uint8_t  chargeState;       // 0=idle 1=charge 2=discharge
  uint8_t  chargeMOS;
  uint8_t  dischargeMOS;
  uint8_t  bmsLifeCycles;
  uint32_t remainCapacity;    // mAh
  uint8_t  cellStringCount;
  uint8_t  tempSensorCount;
  uint8_t  chargerConnected;
  uint8_t  loadConnected;
  uint8_t  diDoFlags;
  uint16_t cellVoltage[MAX_CELLS];  // mV
  uint8_t  cellVoltageCount;
  int8_t   cellTemp[MAX_TEMPS];     // °C
  uint8_t  cellTempCount;
  uint8_t  fault[8];
  bool     anyFault;
} bms;

// pumpCAN() 이 BMS 응답 프레임을 받으면 여기에 임시 저장 -> 폴링 루프가 읽음.
//  [rev2] volatile 제거: pumpCAN()은 ISR이 아니라 메인 스레드에서 동기
//  폴링으로만 호출되며, 쓰기(pumpCAN) 직후 같은 루프에서 바로 읽으므로
//  경쟁 상태가 없음. volatile은 불필요한 최적화 방해일 뿐.
bool     rxBmsPending = false;
uint8_t  rxBmsDataId  = 0;
uint8_t  rxBmsBuf[8];

/* =================================================================
 *  3. 함수 선언
 * ================================================================= */
void  initCAN();
void  checkCANHealth();
bool  pumpCAN();
void  flushMotorOutput();
void  idleDelay(uint16_t ms);
void  dispatchFrame(uint32_t id, uint8_t *buf, uint8_t len);

// 모터
void  parseMotorMsg1(uint8_t *buf);
void  parseMotorMsg2(uint8_t *buf);
void  printMotorJson();
void  printMotorHuman();

// BMS
void  pollBMSCycle();
void  requestBMSData(uint8_t dataId);
void  parseBMSFrame(uint8_t dataId, uint8_t *d);
void  parseData90(uint8_t *d); void parseData91(uint8_t *d);
void  parseData92(uint8_t *d); void parseData93(uint8_t *d);
void  parseData94(uint8_t *d); void parseData95(uint8_t *d);
void  parseData96(uint8_t *d); void parseData98(uint8_t *d);
void  reportBMS();
void  printBMSJson();
void  printBMSHuman();
void  printFaultStatusHuman();

// 모터 little-endian 2바이트 합치기 (하위 바이트 먼저)
uint16_t readLE16(uint8_t *buf, uint8_t start) {
  return (uint16_t)buf[start] | ((uint16_t)buf[start + 1] << 8);
}

/* =================================================================
 *  setup()
 * ================================================================= */
void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }
  Serial.println(F("# 통합 CAN 수신기 (BMS + 모터컨트롤러) rev2 시작"));

  initCAN();

  lastMotorRx = millis();
  Serial.println(F("# 준비 완료. 수신 대기 중..."));
}

/* =================================================================
 *  loop()
 * ================================================================= */
void loop() {
  pollBMSCycle();          // BMS 한 바퀴 (내부에서 모터도 계속 수신됨)

  reportBMS();             // BMS 결과 출력 (HUMAN/JSON)

  checkCANHealth();        // CAN 컨트롤러 에러 점검 + 복구

  idleDelay(CYCLE_INTERVAL_MS);   // 다음 사이클까지 대기 (모터 수신·출력 지속)
}

/* =================================================================
 *  ★ pumpCAN() - 통합 수신의 심장부  [rev2: 출력 분리]
 *   - 최상단에서 모터 연결 끊김을 항상 검사 (프레임 유무 무관).
 *   - 수신 버퍼에 프레임이 있으면 1개 읽어서 분배:
 *       모터 ID  -> 파싱 + motorPendingOutput 플래그만 세움 (출력 안 함)
 *       BMS 응답 -> rxBmsBuf 에 저장하고 rxBmsPending=true
 *   ※ 실제 모터 출력은 flushMotorOutput()이 '안전한 시점'에만 수행한다.
 *     이렇게 분리해야 긴 BMS 출력/멀티프레임 수신 중에 모터 출력이
 *     끼어들어 시리얼을 막고 RX 버퍼를 넘치게 하는 일이 없다.
 * ================================================================= */
bool pumpCAN() {
  // [rev2] 모터 연결 끊김 감지를 여기로 이동 -> 어디서 호출되든 실시간 평가.
  if (millis() - lastMotorRx > MOTOR_RX_TIMEOUT_MS) {
#if OUTPUT_MODE == OUTPUT_JSON
    Serial.println(F("{\"t\":\"M\",\"status\":\"disconnected\"}"));
#else
    Serial.println(F("# [모터] 연결 끊김 - 수신 없음"));
#endif
    lastMotorRx = millis();   // 경고 도배 방지 (타임아웃마다 1회)
  }

  if (CAN.checkReceive() != CAN_MSGAVAIL) return false;

  unsigned long rawId;
  uint8_t len = 0;
  uint8_t buf[8];
  CAN.readMsgBuf(&rawId, &len, buf);

  uint32_t id = STRIP_EXT_BIT(rawId);   // 확장 프레임 bit31 제거

  if (DEBUG_RAW_CAN) {
    Serial.print(F("# [RAW] 0x")); Serial.print(id, HEX);
    Serial.print(F(" DLC:")); Serial.print(len);
    Serial.print(F(" :"));
    for (uint8_t b = 0; b < len; b++) {
      if (buf[b] < 0x10) Serial.print('0');
      Serial.print(buf[b], HEX); Serial.print(' ');
    }
    Serial.println();
  }

  dispatchFrame(id, buf, len);
  return true;
}

/* =================================================================
 *  dispatchFrame() - ID 를 보고 모터/BMS 로 분배 (출력은 하지 않음)
 * ================================================================= */
void dispatchFrame(uint32_t id, uint8_t *buf, uint8_t len) {
  // ---- 모터컨트롤러 프레임 ----
  if (id == ID_MOTOR_MSG1) {
    parseMotorMsg1(buf);
    motorMsg1Ready = true;
    motorMsg1Time  = millis();      // [rev2] 짝맞춤 창 판정용 타임스탬프
    lastMotorRx    = millis();
    return;
  }
  if (id == ID_MOTOR_MSG2) {
    parseMotorMsg2(buf);
    lastMotorRx = millis();
    // [rev2] Msg1 이 '같은 사이클'(window 이내)에 들어온 경우에만 한 쌍 인정.
    //  Msg2 가 늦거나 Msg1 이 유실돼 시간차가 크면 폐기 -> 사이클 혼선 방지.
    if (motorMsg1Ready &&
        (millis() - motorMsg1Time <= MOTOR_PAIR_WINDOW_MS)) {
      motorPendingOutput = true;    // 출력 예약 (실제 출력은 flushMotorOutput)
    }
    motorMsg1Ready = false;         // 이 Msg1 은 짝지었거나 폐기됨 -> 소비
    return;
  }

  // ---- BMS 응답 프레임 ----  응답 ID = Priority|DataID|PC_ADDR|BMS_ADDR
  if (len == 8 && (id & 0xFF0000FFUL) ==
      (((uint32_t)DALY_PRIO_BYTE << 24) | DALY_BMS_ADDR)) {
    if (((id >> 8) & 0xFF) == DALY_PC_ADDR) {   // PC_ADDR 위치 확인
      rxBmsDataId = (uint8_t)((id >> 16) & 0xFF);
      memcpy(rxBmsBuf, buf, 8);
      rxBmsPending = true;
      return;
    }
  }
  // 그 외 ID 는 무시
}

/* =================================================================
 *  flushMotorOutput() - 예약된 모터 데이터를 '안전한 시점'에 출력
 *   - JSON  : 예약돼 있으면 매번 출력 (웹 최대 갱신률)
 *   - HUMAN : MOTOR_HUMAN_PRINT_MS 마다 출력 (시리얼 모니터 가독성)
 *   ※ pollBMSCycle()의 시간 민감 구간이나 긴 BMS 출력 중에는 호출하지
 *     않는다. idleDelay() 등 안전한 구간에서만 호출.
 * ================================================================= */
void flushMotorOutput() {
  if (!motorPendingOutput) return;
#if OUTPUT_MODE == OUTPUT_JSON
  printMotorJson();
  motorPendingOutput = false;
#else
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= MOTOR_HUMAN_PRINT_MS) {
    printMotorHuman();
    lastPrint = millis();
    motorPendingOutput = false;
  }
  // throttle 로 아직 출력 못 했으면 flag 유지 -> 다음 기회에 (최신값으로)
#endif
}

/* =================================================================
 *  ★ idleDelay() - delay() 의 안전한 대체
 *   ms 동안 멈춰 노는 대신 pumpCAN()(수신)+flushMotorOutput()(출력)을 반복.
 *   여기는 BMS 수신이 진행 중이 아닌 '안전한 구간'이므로 모터 출력 OK.
 * ================================================================= */
void idleDelay(uint16_t ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    pumpCAN();
    flushMotorOutput();
  }
}

/* =================================================================
 *  initCAN()
 * ================================================================= */
void initCAN() {
  Serial.print(F("# MCP2515 초기화 ... "));
  if (CAN.begin(MCP_ANY, CAN_BAUDRATE, MCP_CRYSTAL) != CAN_OK) {
    Serial.println(F("실패"));
    Serial.println(F("# [오류] 배선/크리스털 설정 확인 후 리셋"));
    while (true) { delay(2000); }
  }
  Serial.println(F("성공 (250Kbps)"));
  CAN.setMode(MCP_NORMAL);   // 하드웨어 자동 ACK | 필터 ALL PASS
  Serial.println(F("# NORMAL 모드 | Extended ID | 필터: 전체 통과"));
}

/* =================================================================
 *  checkCANHealth()  [rev2]
 *   [전기공학 맥락] CAN 트랜시버는 비트 에러가 누적되면 TEC 가 증가하고
 *   255 초과 시 스스로 송신을 끊는 BUS_OFF 상태가 된다. 그러면 코드가
 *   조용히 먹통이 되므로 명시적 복구 경로가 필요하다.
 *
 *   [rev2 수정] 기존엔 checkError()로 판정했으나, 이 함수는 BUS_OFF뿐
 *   아니라 단순 RX 버퍼 오버플로우(RX0OVR/RX1OVR)에도 에러를 반환한다.
 *   오버플로우는 '읽기가 늦었다'는 뜻일 뿐이라 칩 리셋 대상이 아니다.
 *   오버플로우로 매 사이클 begin()을 호출하면 오히려 통신이 끊긴다.
 *   -> EFLG 레지스터의 TXBO(BUS_OFF) 비트만 보고 재초기화한다.
 *
 *   ※ getError()는 coryjfowler mcp_can 라이브러리의 공개 함수로,
 *     MCP2515 EFLG 레지스터 값을 그대로 반환한다.
 * ================================================================= */
void checkCANHealth() {
  uint8_t eflg = CAN.getError();          // MCP2515 EFLG 레지스터
  if (eflg & MCP_EFLG_TXBO) {             // 진짜 BUS_OFF 일 때만
    Serial.println(F("# [CAN-ERR] BUS_OFF 감지 -> 재초기화"));
    if (CAN.begin(MCP_ANY, CAN_BAUDRATE, MCP_CRYSTAL) == CAN_OK) {
      CAN.setMode(MCP_NORMAL);
      // [rev2] 재초기화 후 소프트 상태 초기화: BUS_OFF 직전의 반쪽
      //  상태(미완성 Msg1, 대기 중 BMS 프레임)가 복구 후 첫 프레임과
      //  섞여 데이터가 오염되는 것을 방지.
      motorMsg1Ready     = false;
      motorPendingOutput = false;
      rxBmsPending       = false;
      Serial.println(F("# [CAN-ERR] 재초기화 성공 (상태 초기화됨)"));
    } else {
      Serial.println(F("# [CAN-ERR] 재초기화 실패 -> 배선/종단/접지 확인"));
    }
  }
}

/* =================================================================
 *  4. 모터컨트롤러 파싱
 * ================================================================= */
void parseMotorMsg1(uint8_t *buf) {
  motor.busVoltage   = readLE16(buf, 0) * 0.1f;                 // 0.1V/bit
  motor.busCurrent   = readLE16(buf, 2) * 0.1f + (-3200.0f);    // 0.1A/bit, offset -3200
  motor.phaseCurrent = readLE16(buf, 4) * 0.1f + (-3200.0f);    // 0.1A/bit, offset -3200
  motor.speed        = readLE16(buf, 6) * SPEED_RESOLUTION + (-32000.0f);
}

void parseMotorMsg2(uint8_t *buf) {
  motor.controllerTemp = (int)buf[0] - 40;   // 1°C/bit, offset -40
  motor.motorTemp      = (int)buf[1] - 40;   // 1°C/bit, offset -40
  motor.accelerator    = buf[2];             // 1%/bit
  motor.gear           =  buf[3]       & 0x07;   // bit2-0
  motor.brake          = (buf[3] >> 3) & 0x01;   // bit3
  motor.opMode         = (buf[3] >> 4) & 0x07;   // bit6-4
  motor.dcContactor    = (buf[3] >> 7) & 0x01;   // bit7
  motor.errByte4       = buf[4];
  motor.errByte5       = buf[5];
  motor.errByte6       = buf[6];
  motor.lifeSignal     = (buf[7] >> 4) & 0x0F;
}

// [JSON] 모터 데이터 한 줄
void printMotorJson() {
  Serial.print(F("{\"t\":\"M\""));
  Serial.print(F(",\"busV\":"));   Serial.print(motor.busVoltage, 1);
  Serial.print(F(",\"busA\":"));   Serial.print(motor.busCurrent, 1);
  Serial.print(F(",\"phaseA\":")); Serial.print(motor.phaseCurrent, 1);
  Serial.print(F(",\"rpm\":"));    Serial.print(motor.speed, 0);
  Serial.print(F(",\"ctrlT\":"));  Serial.print(motor.controllerTemp);
  Serial.print(F(",\"motorT\":")); Serial.print(motor.motorTemp);
  Serial.print(F(",\"accel\":"));  Serial.print(motor.accelerator);
  Serial.print(F(",\"gear\":"));   Serial.print(motor.gear);
  Serial.print(F(",\"brake\":"));  Serial.print(motor.brake ? 1 : 0);
  Serial.print(F(",\"err4\":"));   Serial.print(motor.errByte4);
  Serial.print(F(",\"err5\":"));   Serial.print(motor.errByte5);
  Serial.print(F(",\"err6\":"));   Serial.print(motor.errByte6);
  Serial.print(F(",\"life\":"));   Serial.print(motor.lifeSignal);
  Serial.println(F("}"));
}

// [HUMAN] 모터 데이터 텍스트 블록
void printMotorHuman() {
  const char* gearNames[] = {"N/A", "R", "N", "D1", "D2", "D3", "S", "P"};

  Serial.println(F("----- [모터컨트롤러] ----------------"));
  Serial.print(F("Bus 전압    : ")); Serial.print(motor.busVoltage, 1);  Serial.println(F(" V"));
  Serial.print(F("Bus 전류    : ")); Serial.print(motor.busCurrent, 1);  Serial.println(F(" A"));
  Serial.print(F("Phase 전류  : ")); Serial.print(motor.phaseCurrent, 1);Serial.println(F(" A"));
  Serial.print(F("속도        : ")); Serial.print(motor.speed, 0);       Serial.println(F(" rpm"));
  Serial.print(F("컨트롤러 온도: ")); Serial.print(motor.controllerTemp); Serial.println(F(" C"));
  Serial.print(F("모터 온도   : ")); Serial.print(motor.motorTemp);      Serial.println(F(" C"));
  Serial.print(F("가속페달    : ")); Serial.print(motor.accelerator);    Serial.println(F(" %"));
  Serial.print(F("기어        : ")); Serial.println(gearNames[motor.gear & 0x07]);
  Serial.print(F("브레이크    : ")); Serial.println(motor.brake ? F("작동") : F("해제"));
  Serial.print(F("DC 컨택터   : ")); Serial.println(motor.dcContactor ? F("ON") : F("OFF"));
  Serial.print(F("에러 4/5/6  : "));
  Serial.print(motor.errByte4); Serial.print('/');
  Serial.print(motor.errByte5); Serial.print('/');
  Serial.println(motor.errByte6);
  Serial.print(F("Life 시그널 : ")); Serial.println(motor.lifeSignal);
  Serial.println();
}

/* =================================================================
 *  5. BMS 폴링 사이클
 * ================================================================= */
void pollBMSCycle() {
  static const uint8_t dataIds[NUM_DATA_IDS] = {
    0x90, 0x91, 0x92, 0x93, 0x94, 0x95, 0x96, 0x98
  };

  for (uint8_t i = 0; i < NUM_DATA_IDS; i++) {
    uint8_t  id         = dataIds[i];
    bool     multiFrame = (id == 0x95 || id == 0x96);
    uint32_t timeout    = multiFrame ? MULTIFRAME_TIMEOUT_MS
                                     : RESPONSE_TIMEOUT_MS;
    bool     gotResp    = false;

    uint8_t  expectedFrames = 0;
    uint16_t seenFramesMask = 0;

    if (id == 0x95) {
      bms.cellVoltageCount = 0;
      memset(bms.cellVoltage, 0, sizeof(bms.cellVoltage));
      if (bms.cellStringCount > 0)
        expectedFrames = (bms.cellStringCount + 2) / 3;  // 셀 3개/프레임
    }
    if (id == 0x96) {
      bms.cellTempCount = 0;
      memset(bms.cellTemp, 0, sizeof(bms.cellTemp));
      if (bms.tempSensorCount > 0)
        expectedFrames = (bms.tempSensorCount + 6) / 7;  // 센서 7개/프레임
    }

    rxBmsPending = false;
    requestBMSData(id);

    unsigned long t0        = millis();
    unsigned long lastFrame = t0;

    // 응답 대기 루프: pumpCAN()만 호출(수신·파싱). 모터 출력은 하지 않아
    //  멀티프레임 연속 수신 중 시리얼 블로킹으로 프레임을 놓치지 않는다.
    while (millis() - t0 < timeout) {
      pumpCAN();

      if (rxBmsPending) {            // pumpCAN() 직후 즉시 소비 (덮어쓰기 없음)
        rxBmsPending = false;
        if (rxBmsDataId == id) {
          parseBMSFrame(rxBmsDataId, rxBmsBuf);
          gotResp   = true;
          lastFrame = millis();

          if (multiFrame) {
            uint8_t fn = rxBmsBuf[0];   // 프레임 번호 (데이터시트: 0부터 시작)
            if (fn < 16) seenFramesMask |= ((uint16_t)1 << fn);
          } else {
            break;
          }
        }
      }

      if (multiFrame) {
        if (expectedFrames > 0) {
          uint16_t fullMask = (expectedFrames >= 16)
              ? 0xFFFF
              : (uint16_t)(((uint16_t)1 << expectedFrames) - 1);
          if ((seenFramesMask & fullMask) == fullMask) break;
        } else if (gotResp &&
                   (millis() - lastFrame > INTERFRAME_GAP_MS)) {
          break;
        }
      }
    }

    // --- 이번 사이클 수신 결과 판정 (stale 표시용) ---
    if (multiFrame) {
      if (expectedFrames > 0) {
        uint16_t fullMask = (expectedFrames >= 16)
            ? 0xFFFF
            : (uint16_t)(((uint16_t)1 << expectedFrames) - 1);
        gDataValid[i] = ((seenFramesMask & fullMask) == fullMask);
      } else {
        // [rev2] 0x94 미수신으로 예상 프레임 수를 모르는 경우:
        //  완전 수신 여부를 확인할 방법이 없으므로 보수적으로 stale 처리.
        //  (부분 수신을 valid=1 로 거짓 표시하던 버그 수정)
        gDataValid[i] = false;
      }
    } else {
      gDataValid[i] = gotResp;
    }

    if (!gDataValid[i]) {
      Serial.print(F("# [BMS] 응답 없음/불완전  DataID=0x"));
      if (id < 0x10) Serial.print('0');
      Serial.println(id, HEX);
    }

    idleDelay(REQ_INTERVAL_MS);    // 다음 요청까지 대기 (모터 수신·출력 지속)
  }
}

void requestBMSData(uint8_t dataId) {
  uint32_t txId    = MAKE_TX_ID(dataId);
  uint8_t  txBuf[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  CAN.sendMsgBuf(txId, 1, 8, txBuf);   // ext=1 -> 확장 29비트
}

void parseBMSFrame(uint8_t dataId, uint8_t *d) {
  switch (dataId) {
    case 0x90: parseData90(d); break;
    case 0x91: parseData91(d); break;
    case 0x92: parseData92(d); break;
    case 0x93: parseData93(d); break;
    case 0x94: parseData94(d); break;
    case 0x95: parseData95(d); break;
    case 0x96: parseData96(d); break;
    case 0x98: parseData98(d); break;
  }
}

// 0x90 - 총전압/수집전압/전류/SOC (big-endian)
void parseData90(uint8_t *d) {
  bms.packVoltage   = (float)(((uint16_t)d[0] << 8) | d[1]) * 0.1f;
  bms.gatherVoltage = (float)(((uint16_t)d[2] << 8) | d[3]) * 0.1f;
  uint16_t rawCur   = ((uint16_t)d[4] << 8) | d[5];
  bms.current       = ((int32_t)rawCur - 30000) * 0.1f;   // offset 30000
  bms.soc           = (float)(((uint16_t)d[6] << 8) | d[7]) * 0.1f;
}

// 0x91 - 셀 전압 최대/최소
void parseData91(uint8_t *d) {
  bms.maxCellVoltage = ((uint16_t)d[0] << 8) | d[1];
  bms.maxCellNo      = d[2];
  bms.minCellVoltage = ((uint16_t)d[3] << 8) | d[4];
  bms.minCellNo      = d[5];
}

// 0x92 - 온도 최대/최소 (raw - 40 = °C)
void parseData92(uint8_t *d) {
  bms.maxTemp         = (int8_t)((int16_t)d[0] - 40);
  bms.maxTempSensorNo = d[1];
  bms.minTemp         = (int8_t)((int16_t)d[2] - 40);
  bms.minTempSensorNo = d[3];
}

// 0x93 - MOS 상태 / 잔여 용량
void parseData93(uint8_t *d) {
  bms.chargeState    = d[0];
  bms.chargeMOS      = d[1];
  bms.dischargeMOS   = d[2];
  bms.bmsLifeCycles  = d[3];
  bms.remainCapacity = ((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16)
                     | ((uint32_t)d[6] <<  8) |  (uint32_t)d[7];
}

// 0x94 - 구성 정보
void parseData94(uint8_t *d) {
  bms.cellStringCount  = d[0];
  bms.tempSensorCount  = d[1];
  bms.chargerConnected = d[2];
  bms.loadConnected    = d[3];
  bms.diDoFlags        = d[4];
}

// 0x95 - 개별 셀 전압 (멀티프레임, 프레임당 3셀, 프레임번호 0부터)
void parseData95(uint8_t *d) {
  uint8_t frameNum = d[0];
  if (frameNum == 0xFF) return;
  for (uint8_t i = 0; i < 3; i++) {
    uint8_t  cellIdx = frameNum * 3 + i;
    uint16_t volt    = ((uint16_t)d[1 + i * 2] << 8) | d[2 + i * 2];
    if (cellIdx < MAX_CELLS) {
      bms.cellVoltage[cellIdx] = volt;
      if (cellIdx + 1 > bms.cellVoltageCount)
        bms.cellVoltageCount = cellIdx + 1;
    }
  }
}

// 0x96 - 개별 셀 온도 (멀티프레임, 프레임당 7센서, 프레임번호 0부터)
void parseData96(uint8_t *d) {
  uint8_t frameNum = d[0];
  if (frameNum == 0xFF) return;
  for (uint8_t i = 0; i < 7; i++) {
    uint8_t sensorIdx = frameNum * 7 + i;
    if (sensorIdx < MAX_TEMPS) {
      bms.cellTemp[sensorIdx] = (int8_t)((int16_t)d[1 + i] - 40);
      if (sensorIdx + 1 > bms.cellTempCount)
        bms.cellTempCount = sensorIdx + 1;
    }
  }
}

// 0x98 - 고장 상태 (byte0~6 비트필드, byte7 코드)
void parseData98(uint8_t *d) {
  bms.anyFault = false;
  for (uint8_t i = 0; i < 8; i++) {
    bms.fault[i] = d[i];
    if (i < 7 && d[i] != 0) bms.anyFault = true;   // byte7 제외
  }
}

/* =================================================================
 *  6. BMS 출력
 *   [rev2] 긴 출력 중에도 pumpCAN()을 주기적으로 호출해 MCP2515 RX
 *   버퍼를 비워준다. pumpCAN()은 출력을 하지 않으므로(수신·파싱만)
 *   BMS 리포트가 모터 출력에 의해 끊기지 않으며, 그 사이 도착한
 *   모터 프레임은 파싱돼 두었다가 이후 idleDelay 에서 출력된다.
 * ================================================================= */
void reportBMS() {
#if OUTPUT_MODE == OUTPUT_JSON
  printBMSJson();
#else
  printBMSHuman();
#endif
}

// [JSON] BMS 데이터 한 줄
void printBMSJson() {
  uint8_t validMask = 0;
  for (uint8_t i = 0; i < NUM_DATA_IDS; i++)
    if (gDataValid[i]) validMask |= (1 << i);

  Serial.print(F("{\"t\":\"B\""));
  Serial.print(F(",\"packV\":"));  Serial.print(bms.packVoltage, 1);
  Serial.print(F(",\"gathV\":"));  Serial.print(bms.gatherVoltage, 1);
  Serial.print(F(",\"curr\":"));   Serial.print(bms.current, 1);
  Serial.print(F(",\"soc\":"));    Serial.print(bms.soc, 1);
  Serial.print(F(",\"maxCV\":"));  Serial.print(bms.maxCellVoltage);
  Serial.print(F(",\"maxCNo\":")); Serial.print(bms.maxCellNo);
  Serial.print(F(",\"minCV\":"));  Serial.print(bms.minCellVoltage);
  Serial.print(F(",\"minCNo\":")); Serial.print(bms.minCellNo);
  Serial.print(F(",\"maxT\":"));   Serial.print(bms.maxTemp);
  Serial.print(F(",\"minT\":"));   Serial.print(bms.minTemp);
  Serial.print(F(",\"state\":")); Serial.print(bms.chargeState);
  Serial.print(F(",\"chgMOS\":")); Serial.print(bms.chargeMOS);
  Serial.print(F(",\"disMOS\":")); Serial.print(bms.dischargeMOS);
  Serial.print(F(",\"remCap\":")); Serial.print(bms.remainCapacity);
  Serial.print(F(",\"cells\":"));  Serial.print(bms.cellStringCount);
  Serial.print(F(",\"sensors\":"));Serial.print(bms.tempSensorCount);

  Serial.print(F(",\"cellV\":["));
  for (uint8_t i = 0; i < bms.cellVoltageCount; i++) {
    if (i) Serial.print(',');
    Serial.print(bms.cellVoltage[i]);
    pumpCAN();                       // [rev2] 출력 중 RX 버퍼 비우기
  }
  Serial.print(F("]"));

  Serial.print(F(",\"cellT\":["));
  for (uint8_t i = 0; i < bms.cellTempCount; i++) {
    if (i) Serial.print(',');
    Serial.print(bms.cellTemp[i]);
    pumpCAN();                       // [rev2] 출력 중 RX 버퍼 비우기
  }
  Serial.print(F("]"));

  Serial.print(F(",\"fault\":["));
  for (uint8_t i = 0; i < 8; i++) {
    if (i) Serial.print(',');
    Serial.print(bms.fault[i]);
  }
  Serial.print(F("]"));
  Serial.print(F(",\"anyFault\":")); Serial.print(bms.anyFault ? 1 : 0);
  Serial.print(F(",\"valid\":")); Serial.print(validMask);
  Serial.println(F("}"));
}

// [HUMAN] BMS 데이터 텍스트 리포트
//  ※ 출력량이 많아 시리얼 블로킹이 길다. 각 구획 경계마다 pumpCAN()을
//    호출해 그 사이 도착하는 모터 프레임이 RX 버퍼에서 유실되지 않게 한다.
void printBMSHuman() {
  Serial.println();
  Serial.println(F("====================================================="));
  Serial.println(F("  [Daly BMS]  Battery Status Report                  "));
  Serial.println(F("====================================================="));
  pumpCAN();

  if (!gDataValid[IDX_90])
    Serial.println(F(">> (!) 0x90 미수신: 전압/전류/SOC는 이전 사이클 값"));
  Serial.print(F("Pack Voltage   : ")); Serial.print(bms.packVoltage,   1); Serial.println(F(" V"));
  Serial.print(F("Gather Voltage : ")); Serial.print(bms.gatherVoltage, 1); Serial.println(F(" V"));
  Serial.print(F("Current        : ")); Serial.print(bms.current,       1);
  Serial.println(F(" A  (+ Charge / - Discharge)"));
  Serial.print(F("SOC            : ")); Serial.print(bms.soc, 1); Serial.println(F(" %"));
  Serial.println(F("-----------------------------------------------------"));
  pumpCAN();

  if (!gDataValid[IDX_91])
    Serial.println(F(">> (!) 0x91 미수신: 셀 전압 극값은 이전 사이클 값"));
  Serial.print(F("Max Cell Volt  : ")); Serial.print(bms.maxCellVoltage);
  Serial.print(F(" mV  (Cell #")); Serial.print(bms.maxCellNo); Serial.println(F(")"));
  Serial.print(F("Min Cell Volt  : ")); Serial.print(bms.minCellVoltage);
  Serial.print(F(" mV  (Cell #")); Serial.print(bms.minCellNo); Serial.println(F(")"));
  Serial.print(F("Voltage Diff   : "));
  Serial.print(bms.maxCellVoltage - bms.minCellVoltage); Serial.println(F(" mV"));
  Serial.println(F("-----------------------------------------------------"));
  pumpCAN();

  if (!gDataValid[IDX_92])
    Serial.println(F(">> (!) 0x92 미수신: 온도 극값은 이전 사이클 값"));
  Serial.print(F("Max Temp       : ")); Serial.print(bms.maxTemp);
  Serial.print(F(" C  (Sensor #")); Serial.print(bms.maxTempSensorNo); Serial.println(F(")"));
  Serial.print(F("Min Temp       : ")); Serial.print(bms.minTemp);
  Serial.print(F(" C  (Sensor #")); Serial.print(bms.minTempSensorNo); Serial.println(F(")"));
  Serial.println(F("-----------------------------------------------------"));
  pumpCAN();

  if (!gDataValid[IDX_93])
    Serial.println(F(">> (!) 0x93 미수신: MOS/용량 정보는 이전 사이클 값"));
  const char* stateNames[] = {"Idle", "Charging", "Discharging"};
  Serial.print(F("Battery State  : "));
  Serial.println(bms.chargeState < 3 ? stateNames[bms.chargeState] : "Unknown");
  Serial.print(F("Charge MOS     : ")); Serial.println(bms.chargeMOS    ? F("ON") : F("OFF"));
  Serial.print(F("Discharge MOS  : ")); Serial.println(bms.dischargeMOS ? F("ON") : F("OFF"));
  Serial.print(F("BMS Life       : ")); Serial.print(bms.bmsLifeCycles); Serial.println(F(" cycles"));
  Serial.print(F("Remain Cap     : ")); Serial.print(bms.remainCapacity); Serial.println(F(" mAh"));
  Serial.println(F("-----------------------------------------------------"));
  pumpCAN();

  if (!gDataValid[IDX_94])
    Serial.println(F(">> (!) 0x94 미수신: 구성 정보는 이전 사이클 값"));
  Serial.print(F("Cell Strings   : ")); Serial.println(bms.cellStringCount);
  Serial.print(F("Temp Sensors   : ")); Serial.println(bms.tempSensorCount);
  Serial.print(F("Charger        : ")); Serial.println(bms.chargerConnected ? F("Connected") : F("Disconnected"));
  Serial.print(F("Load           : ")); Serial.println(bms.loadConnected    ? F("Connected") : F("Disconnected"));
  Serial.print(F("DI Status      : "));
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print(F("DI")); Serial.print(i + 1); Serial.print('=');
    Serial.print((bms.diDoFlags >> i) & 1); Serial.print(' ');
  }
  Serial.println();
  Serial.print(F("DO Status      : "));
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print(F("DO")); Serial.print(i + 1); Serial.print('=');
    Serial.print((bms.diDoFlags >> (i + 4)) & 1); Serial.print(' ');
  }
  Serial.println();
  Serial.println(F("-----------------------------------------------------"));
  pumpCAN();

  if (!gDataValid[IDX_95])
    Serial.println(F(">> (!) 0x95 미수신/불완전: 셀 전압은 이전/부분 값"));
  uint8_t showCells = bms.cellVoltageCount;
  if (bms.cellStringCount > 0 && bms.cellStringCount < showCells)
    showCells = bms.cellStringCount;
  if (showCells > 0) {
    Serial.print(F("Cell Voltages  : (")); Serial.print(showCells); Serial.println(F(" cells)"));
    for (uint8_t i = 0; i < showCells; i++) {
      Serial.print(F("  Cell"));
      if (i + 1 < 10) Serial.print(' ');
      Serial.print(i + 1); Serial.print(F(": "));
      Serial.print(bms.cellVoltage[i]); Serial.println(F(" mV"));
      pumpCAN();                       // [rev2] 출력 중 RX 버퍼 비우기
    }
  } else {
    Serial.println(F("Cell Voltages  : (no data)"));
  }
  Serial.println(F("-----------------------------------------------------"));
  pumpCAN();

  if (!gDataValid[IDX_96])
    Serial.println(F(">> (!) 0x96 미수신/불완전: 셀 온도는 이전/부분 값"));
  uint8_t showTemps = bms.cellTempCount;
  if (bms.tempSensorCount > 0 && bms.tempSensorCount < showTemps)
    showTemps = bms.tempSensorCount;
  if (showTemps > 0) {
    Serial.print(F("Cell Temps     : (")); Serial.print(showTemps); Serial.println(F(" sensors)"));
    for (uint8_t i = 0; i < showTemps; i++) {
      Serial.print(F("  Sensor"));
      if (i + 1 < 10) Serial.print(' ');
      Serial.print(i + 1); Serial.print(F(": "));
      Serial.print(bms.cellTemp[i]); Serial.println(F(" C"));
      pumpCAN();                       // [rev2] 출력 중 RX 버퍼 비우기
    }
  } else {
    Serial.println(F("Cell Temps     : (no data)"));
  }
  Serial.println(F("-----------------------------------------------------"));
  pumpCAN();

  if (!gDataValid[IDX_98])
    Serial.println(F(">> (!) 0x98 미수신: 고장 상태는 이전 사이클 값"));
  Serial.print(F("Fault Status   : "));
  if (!bms.anyFault) {
    Serial.println(F("No Faults"));
  } else {
    Serial.println(F("!!! FAULT(S) DETECTED !!!"));
    printFaultStatusHuman();
  }

  if (bms.fault[7] != 0) {
    Serial.print(F("Fault Code     : 0x"));
    if (bms.fault[7] < 0x10) Serial.print('0');
    Serial.print(bms.fault[7], HEX);
    Serial.println(F("  (byte7 / 의미는 BMS 모델별 확인 필요)"));
  }

  Serial.println(F("====================================================="));
  Serial.println();
}

// [HUMAN] 0x98 고장 비트(byte0~6) 디코딩 출력
void printFaultStatusHuman() {
  // Byte 0 - 전압 고장
  if (bms.fault[0] & 0x01) Serial.println(F("  [ALARM] Cell over-voltage     Lv1"));
  if (bms.fault[0] & 0x02) Serial.println(F("  [PROT ] Cell over-voltage     Lv2"));
  if (bms.fault[0] & 0x04) Serial.println(F("  [ALARM] Cell under-voltage    Lv1"));
  if (bms.fault[0] & 0x08) Serial.println(F("  [PROT ] Cell under-voltage    Lv2"));
  if (bms.fault[0] & 0x10) Serial.println(F("  [ALARM] Pack over-voltage     Lv1"));
  if (bms.fault[0] & 0x20) Serial.println(F("  [PROT ] Pack over-voltage     Lv2"));
  if (bms.fault[0] & 0x40) Serial.println(F("  [ALARM] Pack under-voltage    Lv1"));
  if (bms.fault[0] & 0x80) Serial.println(F("  [PROT ] Pack under-voltage    Lv2"));
  pumpCAN();

  // Byte 1 - 온도 고장
  if (bms.fault[1] & 0x01) Serial.println(F("  [ALARM] Charge temp high      Lv1"));
  if (bms.fault[1] & 0x02) Serial.println(F("  [PROT ] Charge temp high      Lv2"));
  if (bms.fault[1] & 0x04) Serial.println(F("  [ALARM] Charge temp low       Lv1"));
  if (bms.fault[1] & 0x08) Serial.println(F("  [PROT ] Charge temp low       Lv2"));
  if (bms.fault[1] & 0x10) Serial.println(F("  [ALARM] Discharge temp high   Lv1"));
  if (bms.fault[1] & 0x20) Serial.println(F("  [PROT ] Discharge temp high   Lv2"));
  if (bms.fault[1] & 0x40) Serial.println(F("  [ALARM] Discharge temp low    Lv1"));
  if (bms.fault[1] & 0x80) Serial.println(F("  [PROT ] Discharge temp low    Lv2"));
  pumpCAN();

  // Byte 2 - 과전류 / SOC 고장
  if (bms.fault[2] & 0x01) Serial.println(F("  [ALARM] Charge overcurrent    Lv1"));
  if (bms.fault[2] & 0x02) Serial.println(F("  [PROT ] Charge overcurrent    Lv2"));
  if (bms.fault[2] & 0x04) Serial.println(F("  [ALARM] Discharge overcurrent Lv1"));
  if (bms.fault[2] & 0x08) Serial.println(F("  [PROT ] Discharge overcurrent Lv2"));
  if (bms.fault[2] & 0x10) Serial.println(F("  [ALARM] SOC high              Lv1"));
  if (bms.fault[2] & 0x20) Serial.println(F("  [PROT ] SOC high              Lv2"));
  if (bms.fault[2] & 0x40) Serial.println(F("  [ALARM] SOC low               Lv1"));
  if (bms.fault[2] & 0x80) Serial.println(F("  [PROT ] SOC low               Lv2"));
  pumpCAN();

  // Byte 3 - 차이값 고장
  if (bms.fault[3] & 0x01) Serial.println(F("  [ALARM] Voltage difference    Lv1"));
  if (bms.fault[3] & 0x02) Serial.println(F("  [PROT ] Voltage difference    Lv2"));
  if (bms.fault[3] & 0x04) Serial.println(F("  [ALARM] Temp difference       Lv1"));
  if (bms.fault[3] & 0x08) Serial.println(F("  [PROT ] Temp difference       Lv2"));

  // Byte 4 - MOS 고장
  if (bms.fault[4] & 0x01) Serial.println(F("  [ERROR] Chg MOS temp high alarm"));
  if (bms.fault[4] & 0x02) Serial.println(F("  [ERROR] Dischg MOS temp high alarm"));
  if (bms.fault[4] & 0x04) Serial.println(F("  [ERROR] Chg MOS temp sensor error"));
  if (bms.fault[4] & 0x08) Serial.println(F("  [ERROR] Dischg MOS temp sensor error"));
  if (bms.fault[4] & 0x10) Serial.println(F("  [ERROR] Chg MOS adhesion error"));
  if (bms.fault[4] & 0x20) Serial.println(F("  [ERROR] Dischg MOS adhesion error"));
  if (bms.fault[4] & 0x40) Serial.println(F("  [ERROR] Chg MOS open circuit"));
  if (bms.fault[4] & 0x80) Serial.println(F("  [ERROR] Dischg MOS open circuit"));
  pumpCAN();

  // Byte 5 - 시스템 오류
  if (bms.fault[5] & 0x01) Serial.println(F("  [ERROR] AFE collect chip error"));
  if (bms.fault[5] & 0x02) Serial.println(F("  [ERROR] Voltage collect dropped"));
  if (bms.fault[5] & 0x04) Serial.println(F("  [ERROR] Cell temp sensor error"));
  if (bms.fault[5] & 0x08) Serial.println(F("  [ERROR] EEPROM error"));
  if (bms.fault[5] & 0x10) Serial.println(F("  [ERROR] RTC error"));
  if (bms.fault[5] & 0x20) Serial.println(F("  [ERROR] Precharge failure"));
  if (bms.fault[5] & 0x40) Serial.println(F("  [ERROR] Communication failure"));
  if (bms.fault[5] & 0x80) Serial.println(F("  [ERROR] Internal communication failure"));
  pumpCAN();

  // Byte 6 - 보호 고장
  if (bms.fault[6] & 0x01) Serial.println(F("  [ERROR] Current module fault"));
  if (bms.fault[6] & 0x02) Serial.println(F("  [ERROR] Sum voltage detect fault"));
  if (bms.fault[6] & 0x04) Serial.println(F("  [PROT ] Short circuit protection"));
  if (bms.fault[6] & 0x08) Serial.println(F("  [PROT ] Low voltage forbidden charge"));
}
