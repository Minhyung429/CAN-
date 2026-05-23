/*
 * ============================================================
 *  Daly BMS CAN Reader  |  Arduino + MCP2515
 *  - 출력 토글 버전 (HUMAN / JSON)
 *  - AI 교차검수 반영 수정본 (rev2)
 *  Protocol Source: Daly CAN Communications Protocol V1.0
 * ============================================================
 *
 *  Library : MCP_CAN_lib by Cory J. Fowler
 *  Install : Arduino IDE -> Library Manager -> "MCP_CAN"
 *
 * ============================================================
 *  !! 사용 범위 (IMPORTANT) !!
 *  이 파일은 'BMS 단독 실습용' 입니다 — 버스에 BMS와 아두이노만
 *  연결된 환경을 가정합니다. 이 경우 delay() 동안 들어올 다른
 *  장비의 트래픽이 없으므로 delay() 사용이 안전합니다.
 *  모터컨트롤러 등과 버스를 공유하는 경우에는 반드시
 *  Integrated_CAN_Receiver.ino (delay 없는 pumpCAN/idleDelay 구조)
 *  를 사용하십시오.
 * ============================================================
 *  변경 이력 (검수 반영분) - CAN 통신 로직은 검증 완료
 * ============================================================
 *  [반영]     MAX_TEMPS 16 -> 24  (0x96 온도센서 최대 21슬롯 대응)
 *  [반영]     멀티프레임 완료 판정: 0x94의 셀/센서 개수로 판정
 *  [반영]     CAN 컨트롤러 에러 점검 + 재초기화 복구
 *  [반영]     미수신 항목에 stale(이전 사이클 값) 경고 표시
 *  [수정채택] Fault code(byte7)는 'FAULT' 판정에서 분리, 별도 표시
 *  ----------------------------------------------------------
 *  [rev2 — AI 교차검수 반영]
 *   (A) [MAJOR] checkCANHealth(): checkError()는 단순 RX 오버플로우
 *       에도 에러를 반환 -> EFLG 레지스터의 BUS_OFF(TXBO) 비트만
 *       보고 재초기화하도록 변경.
 *   (B) [MAJOR] 멀티프레임 완료 판정: 0x94 미수신(예상 프레임 수=0)
 *       시 부분 수신을 valid로 거짓 표시하던 것 -> stale 처리.
 *   ※ 멀티프레임 프레임번호는 데이터시트 확인 결과 '0부터 시작'.
 *      (Daly 프로토콜 원문: "frame number, starting from 0")
 * ============================================================
 *  !! 안전 경고 (SAFETY WARNING) !!
 *  - 이 코드는 읽기 전용입니다. BMS 제어/쓰기 명령 없음.
 *  - 실차 연결 전 확인: CAN_H/L 극성, 공통접지, 120ohm 종단저항,
 *    로직 레벨 전압, (가능하면) CAN 분석기로 버스 신호 확인.
 * ============================================================
 */

#include <SPI.h>
#include <mcp_can.h>

// ============================================================
//  [출력 모드 설정]
//   OUTPUT_HUMAN : 시리얼 모니터용 사람이 읽는 텍스트 리포트
//   OUTPUT_JSON  : 웹페이지가 파싱하는 JSON 한 줄
//   ※ 출력 규칙: '#' 시작 = 진단 메시지(웹 무시), '{' 시작 = 데이터
// ============================================================
#define OUTPUT_HUMAN  0
#define OUTPUT_JSON   1

#define OUTPUT_MODE   OUTPUT_HUMAN   // ★ 이 줄만 바꾸면 출력 형식 전환

// ============================================================
//  [설정값] 하드웨어에 맞게 수정하세요
// ============================================================

#define CAN_CS_PIN    10     // SPI Chip Select
#define CAN_INT_PIN    2     // Interrupt (폴링 모드에서 미사용, 예약)

// MCP2515 크리스탈 주파수 (MCP_8MHZ: 파란 모듈 대부분 / MCP_16MHZ)
#define MCP2515_CRYSTAL   MCP_8MHZ

// CAN 속도 - Daly BMS 프로토콜 기준 250 kbps
#define CAN_BAUD    CAN_250KBPS

// Raw CAN 프레임 디버그 출력 (실습 중 프레임이 안 보일 때 true 로)
#define DEBUG_RAW_CAN   false

// 타이밍 설정 (ms)
#define REQ_INTERVAL_MS       150
#define CYCLE_INTERVAL_MS    3000
#define RESPONSE_TIMEOUT_MS   500
#define MULTIFRAME_TIMEOUT_MS 1500
#define INTERFRAME_GAP_MS     500

// MCP2515 EFLG 레지스터의 BUS_OFF(TXBO) 비트 (MCP2515 데이터시트 기준 bit5).
#define MCP_EFLG_TXBO   0x20

// ============================================================
//  Daly CAN 프로토콜 주소 (문서 기준, 변경 금지)
// ============================================================
#define DALY_BMS_ADDR   0x01
#define DALY_PC_ADDR    0x40
#define DALY_PRIO_BYTE  0x18

#define MAX_CELLS   48
#define MAX_TEMPS   24         // 0x96 최대 3프레임 x 7 = 21슬롯 대응

// ============================================================
//  CAN ID 생성 매크로 (Daly 프로토콜 문서 §2.3 기준)
// ============================================================
#define MAKE_TX_ID(did) \
    (((uint32_t)DALY_PRIO_BYTE << 24) | \
     ((uint32_t)(did)          << 16) | \
     ((uint32_t)DALY_BMS_ADDR <<  8) | \
      (uint32_t)DALY_PC_ADDR)

#define MAKE_RX_ID(did) \
    (((uint32_t)DALY_PRIO_BYTE << 24) | \
     ((uint32_t)(did)          << 16) | \
     ((uint32_t)DALY_PC_ADDR  <<  8) | \
      (uint32_t)DALY_BMS_ADDR)

#define STRIP_EXT_BIT(id)   ((id) & 0x1FFFFFFFUL)

// ============================================================
//  Data ID 인덱스 (loop의 dataIds 배열 순서와 1:1 대응)
// ============================================================
enum {
    IDX_90, IDX_91, IDX_92, IDX_93,
    IDX_94, IDX_95, IDX_96, IDX_98,
    NUM_DATA_IDS
};

bool gDataValid[NUM_DATA_IDS] = { false };

// ============================================================
//  BMS 데이터 구조체
// ============================================================
struct BMS_Status {
    float    packVoltage;
    float    gatherVoltage;
    float    current;           // 부호 있음, offset 30000, 0.1A
    float    soc;

    uint16_t maxCellVoltage;    // mV
    uint8_t  maxCellNo;
    uint16_t minCellVoltage;    // mV
    uint8_t  minCellNo;

    int8_t   maxTemp;           // C (offset -40)
    uint8_t  maxTempSensorNo;
    int8_t   minTemp;
    uint8_t  minTempSensorNo;

    uint8_t  chargeState;       // 0=idle, 1=charge, 2=discharge
    uint8_t  chargeMOS;
    uint8_t  dischargeMOS;
    uint8_t  bmsLifeCycles;
    uint32_t remainCapacity;    // mAh

    uint8_t  cellStringCount;
    uint8_t  tempSensorCount;
    uint8_t  chargerConnected;
    uint8_t  loadConnected;
    uint8_t  diDoFlags;

    uint16_t cellVoltage[MAX_CELLS]; // mV
    uint8_t  cellVoltageCount;

    int8_t   cellTemp[MAX_TEMPS];    // C
    uint8_t  cellTempCount;

    uint8_t  fault[8];
    bool     anyFault;          // byte0~6 비트필드 기준 (byte7 제외)
} bms;

// ============================================================
//  전역 변수
// ============================================================
MCP_CAN CAN(CAN_CS_PIN);

// ============================================================
//  함수 선언
// ============================================================
void  initCAN();
void  checkCANHealth();
void  requestBMSData(uint8_t dataId);
bool  readCANFrame(uint32_t &canId, uint8_t *data, uint8_t &len);
void  parseBMSFrame(uint32_t canId, uint8_t *data, uint8_t len);
void  parseData90(uint8_t *d);
void  parseData91(uint8_t *d);
void  parseData92(uint8_t *d);
void  parseData93(uint8_t *d);
void  parseData94(uint8_t *d);
void  parseData95(uint8_t *d);
void  parseData96(uint8_t *d);
void  parseData98(uint8_t *d);
void  reportBMS();              // 출력 디스패처 (HUMAN/JSON 분기)
void  printBMSData();           // HUMAN 출력
void  printFaultStatus();       // HUMAN 출력 (고장 비트 디코딩)
void  printBMSDataJson();       // JSON 출력

// ============================================================
//  setup()
// ============================================================
void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println(F("# ====================================================="));
    Serial.println(F("#  Daly BMS CAN Reader rev2  |  Arduino + MCP2515     "));
    Serial.println(F("#  Daly CAN Protocol V1.0  |  250 kbps                "));
    Serial.println(F("# ====================================================="));
    memset(&bms, 0, sizeof(bms));
    initCAN();
    Serial.println(F("# [INFO] Ready. Starting BMS polling..."));
    Serial.println(F("#"));
}

// ============================================================
//  loop()
// ============================================================
void loop() {
    static const uint8_t dataIds[NUM_DATA_IDS] = {
        0x90, 0x91, 0x92, 0x93, 0x94, 0x95, 0x96, 0x98
    };

    for (uint8_t i = 0; i < NUM_DATA_IDS; i++) {
        uint8_t  id         = dataIds[i];
        bool     multiFrame = (id == 0x95 || id == 0x96);
        uint32_t timeout    = multiFrame ? MULTIFRAME_TIMEOUT_MS
                                         : RESPONSE_TIMEOUT_MS;
        uint32_t expectedId = MAKE_RX_ID(id);
        bool     gotResp    = false;

        uint8_t  expectedFrames = 0;   // 0 = 개수 모름 -> gap 폴백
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

        requestBMSData(id);

        unsigned long t0        = millis();
        unsigned long lastFrame = t0;

        while (millis() - t0 < timeout) {
            uint32_t rxId;
            uint8_t  rxData[8];
            uint8_t  rxLen;

            if (readCANFrame(rxId, rxData, rxLen)) {
                uint32_t rawId = STRIP_EXT_BIT(rxId);

                if (DEBUG_RAW_CAN) {
                    Serial.print(F("# [RAW] 0x"));
                    Serial.print(rawId, HEX);
                    Serial.print(F("  DLC:"));
                    Serial.print(rxLen);
                    Serial.print(F("  Data:"));
                    for (uint8_t b = 0; b < rxLen; b++) {
                        if (rxData[b] < 0x10) Serial.print('0');
                        Serial.print(rxData[b], HEX);
                        if (b < rxLen - 1) Serial.print(' ');
                    }
                    Serial.println();
                }

                if (rawId == expectedId && rxLen == 8) {
                    parseBMSFrame(rawId, rxData, rxLen);
                    gotResp   = true;
                    lastFrame = millis();

                    if (multiFrame) {
                        uint8_t fn = rxData[0];   // 프레임 번호 (0부터 시작)
                        if (fn < 16) seenFramesMask |= ((uint16_t)1 << fn);
                    } else {
                        break;  // 단일 프레임은 1개 수신하면 즉시 종료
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
            if (multiFrame && gotResp)
                Serial.print(F("# [PARTIAL] Incomplete multiframe  DataID=0x"));
            else
                Serial.print(F("# [TIMEOUT] No response  DataID=0x"));
            if (id < 0x10) Serial.print('0');
            Serial.println(id, HEX);
        }

        delay(REQ_INTERVAL_MS);
    }

    reportBMS();          // 출력 (OUTPUT_MODE 에 따라 HUMAN/JSON)

    checkCANHealth();     // CAN 컨트롤러 에러 점검 + 복구

    delay(CYCLE_INTERVAL_MS);
}

// ============================================================
//  initCAN()
// ============================================================
void initCAN() {
    Serial.print(F("# [INIT] MCP2515 ... "));
    if (CAN.begin(MCP_ANY, CAN_BAUD, MCP2515_CRYSTAL) != CAN_OK) {
        Serial.println(F("FAILED"));
        Serial.println(F("# [ERROR] 배선 확인: VCC=5V, CS/MOSI/MISO/SCK"));
        Serial.println(F("# [ERROR] 크리스탈 주파수 설정 확인"));
        while (true) {
            Serial.println(F("# [HALTED] CAN init failure. Reset to retry."));
            delay(5000);
        }
    }
    Serial.println(F("OK"));
    CAN.setMode(MCP_NORMAL);
    Serial.println(F("# [INIT] 250 kbps | Extended ID | Filter: ALL PASS"));
}

// ============================================================
//  checkCANHealth()  [rev2]
//   [rev2 수정] checkError()는 BUS_OFF뿐 아니라 단순 RX 버퍼
//   오버플로우(RX0OVR/RX1OVR)에도 에러를 반환한다. 오버플로우는
//   '읽기가 늦었다'는 뜻일 뿐 칩 리셋 대상이 아니다. -> EFLG
//   레지스터의 TXBO(BUS_OFF) 비트만 보고 재초기화한다.
//   ※ getError()는 coryjfowler mcp_can 라이브러리 공개 함수로,
//     MCP2515 EFLG 레지스터 값을 반환한다.
// ============================================================
void checkCANHealth() {
    uint8_t eflg = CAN.getError();          // MCP2515 EFLG 레지스터
    if (eflg & MCP_EFLG_TXBO) {             // 진짜 BUS_OFF 일 때만
        Serial.println(F("# [CAN-ERR] BUS_OFF 감지 -> 재초기화"));
        if (CAN.begin(MCP_ANY, CAN_BAUD, MCP2515_CRYSTAL) == CAN_OK) {
            CAN.setMode(MCP_NORMAL);
            Serial.println(F("# [CAN-ERR] 재초기화 성공"));
        } else {
            Serial.println(F("# [CAN-ERR] 재초기화 실패 -> 배선/종단저항/접지 확인"));
        }
    }
}

// ============================================================
//  requestBMSData()  - 요청 데이터는 모두 0x00 (Reserved)
// ============================================================
void requestBMSData(uint8_t dataId) {
    uint32_t txId    = MAKE_TX_ID(dataId);
    uint8_t  txBuf[8] = {0, 0, 0, 0, 0, 0, 0, 0};

    byte res = CAN.sendMsgBuf(txId, 1, 8, txBuf);  // ext=1 -> 확장 29비트

    if (DEBUG_RAW_CAN) {
        Serial.print(F("# [TX] DataID=0x"));
        if (dataId < 0x10) Serial.print('0');
        Serial.print(dataId, HEX);
        Serial.print(F("  CAN_ID=0x"));
        Serial.print(txId, HEX);
        Serial.println(res == CAN_OK ? F("  [SENT]") : F("  [FAIL]"));
    }
}

// ============================================================
//  readCANFrame()
// ============================================================
bool readCANFrame(uint32_t &canId, uint8_t *data, uint8_t &len) {
    if (CAN.checkReceive() == CAN_MSGAVAIL) {
        CAN.readMsgBuf(&canId, &len, data);
        return true;
    }
    return false;
}

// ============================================================
//  parseBMSFrame()  - 응답 CAN ID bits[23:16] = Data ID
// ============================================================
void parseBMSFrame(uint32_t canId, uint8_t *data, uint8_t len) {
    if (len < 8) return;
    uint8_t dataId = (uint8_t)((canId >> 16) & 0xFF);
    switch (dataId) {
        case 0x90: parseData90(data); break;
        case 0x91: parseData91(data); break;
        case 0x92: parseData92(data); break;
        case 0x93: parseData93(data); break;
        case 0x94: parseData94(data); break;
        case 0x95: parseData95(data); break;
        case 0x96: parseData96(data); break;
        case 0x98: parseData98(data); break;
        default:
            Serial.print(F("# [WARN] Unknown DataID=0x"));
            Serial.println(dataId, HEX);
            break;
    }
}

// ============================================================
//  parseData90() - 총전압 / 수집전압 / 전류 / SOC  (big-endian)
// ============================================================
void parseData90(uint8_t *d) {
    bms.packVoltage   = (float)(((uint16_t)d[0] << 8) | d[1]) * 0.1f;
    bms.gatherVoltage = (float)(((uint16_t)d[2] << 8) | d[3]) * 0.1f;
    uint16_t rawCur   = ((uint16_t)d[4] << 8) | d[5];
    bms.current       = ((int32_t)rawCur - 30000) * 0.1f;
    bms.soc           = (float)(((uint16_t)d[6] << 8) | d[7]) * 0.1f;
}

// ============================================================
//  parseData91() - 셀 전압 최대/최소
// ============================================================
void parseData91(uint8_t *d) {
    bms.maxCellVoltage = ((uint16_t)d[0] << 8) | d[1];
    bms.maxCellNo      = d[2];
    bms.minCellVoltage = ((uint16_t)d[3] << 8) | d[4];
    bms.minCellNo      = d[5];
}

// ============================================================
//  parseData92() - 온도 최대/최소  (raw - 40 = C)
// ============================================================
void parseData92(uint8_t *d) {
    bms.maxTemp         = (int8_t)((int16_t)d[0] - 40);
    bms.maxTempSensorNo = d[1];
    bms.minTemp         = (int8_t)((int16_t)d[2] - 40);
    bms.minTempSensorNo = d[3];
}

// ============================================================
//  parseData93() - MOS 상태 / 잔여 용량
// ============================================================
void parseData93(uint8_t *d) {
    bms.chargeState    = d[0];
    bms.chargeMOS      = d[1];
    bms.dischargeMOS   = d[2];
    bms.bmsLifeCycles  = d[3];
    bms.remainCapacity = ((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16)
                       | ((uint32_t)d[6] <<  8) |  (uint32_t)d[7];
}

// ============================================================
//  parseData94() - 상태 정보 1
// ============================================================
void parseData94(uint8_t *d) {
    bms.cellStringCount  = d[0];
    bms.tempSensorCount  = d[1];
    bms.chargerConnected = d[2];
    bms.loadConnected    = d[3];
    bms.diDoFlags        = d[4];
}

// ============================================================
//  parseData95() - 셀 전압 (멀티프레임, 프레임당 3셀, 프레임번호 0부터)
// ============================================================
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

// ============================================================
//  parseData96() - 셀 온도 (멀티프레임, 프레임당 7센서, 프레임번호 0부터)
// ============================================================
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

// ============================================================
//  parseData98() - 배터리 고장 상태
//   anyFault 는 byte0~6(정의 명확한 비트필드)만으로 판정.
// ============================================================
void parseData98(uint8_t *d) {
    bms.anyFault = false;
    for (uint8_t i = 0; i < 8; i++) {
        bms.fault[i] = d[i];
        if (i < 7 && d[i] != 0) bms.anyFault = true;
    }
}

// ============================================================
//  reportBMS() - 출력 디스패처
// ============================================================
void reportBMS() {
#if OUTPUT_MODE == OUTPUT_JSON
    printBMSDataJson();
#else
    printBMSData();
#endif
}

// ============================================================
//  printBMSDataJson() - [JSON 출력] 웹페이지가 파싱하는 한 줄
//   "t":"B" -> BMS 데이터, "valid" -> 비트마스크(0이면 stale)
//   고장은 raw 8바이트 배열 (웹에서 비트 디코딩)
// ============================================================
void printBMSDataJson() {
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
    Serial.print(F(",\"state\":"));  Serial.print(bms.chargeState);
    Serial.print(F(",\"chgMOS\":")); Serial.print(bms.chargeMOS);
    Serial.print(F(",\"disMOS\":")); Serial.print(bms.dischargeMOS);
    Serial.print(F(",\"remCap\":")); Serial.print(bms.remainCapacity);
    Serial.print(F(",\"cells\":"));  Serial.print(bms.cellStringCount);
    Serial.print(F(",\"sensors\":"));Serial.print(bms.tempSensorCount);

    Serial.print(F(",\"cellV\":["));
    for (uint8_t i = 0; i < bms.cellVoltageCount; i++) {
        if (i) Serial.print(',');
        Serial.print(bms.cellVoltage[i]);
    }
    Serial.print(F("]"));

    Serial.print(F(",\"cellT\":["));
    for (uint8_t i = 0; i < bms.cellTempCount; i++) {
        if (i) Serial.print(',');
        Serial.print(bms.cellTemp[i]);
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

// ============================================================
//  printBMSData() - [HUMAN 출력] 시리얼 모니터용 텍스트 리포트
// ============================================================
void printBMSData() {
    Serial.println();
    Serial.println(F("====================================================="));
    Serial.println(F("  [Daly BMS]  Battery Status Report                  "));
    Serial.println(F("====================================================="));

    if (!gDataValid[IDX_90])
        Serial.println(F(">> (!) 0x90 미수신: 전압/전류/SOC는 이전 사이클 값"));
    Serial.print(F("Pack Voltage   : ")); Serial.print(bms.packVoltage,   1); Serial.println(F(" V"));
    Serial.print(F("Gather Voltage : ")); Serial.print(bms.gatherVoltage, 1); Serial.println(F(" V"));
    Serial.print(F("Current        : ")); Serial.print(bms.current,       1);
    Serial.println(F(" A  (+ Charge / - Discharge)"));
    Serial.print(F("SOC            : ")); Serial.print(bms.soc, 1); Serial.println(F(" %"));

    Serial.println(F("-----------------------------------------------------"));

    if (!gDataValid[IDX_91])
        Serial.println(F(">> (!) 0x91 미수신: 셀 전압 극값은 이전 사이클 값"));
    Serial.print(F("Max Cell Volt  : "));
    Serial.print(bms.maxCellVoltage);
    Serial.print(F(" mV  (Cell #")); Serial.print(bms.maxCellNo); Serial.println(F(")"));
    Serial.print(F("Min Cell Volt  : "));
    Serial.print(bms.minCellVoltage);
    Serial.print(F(" mV  (Cell #")); Serial.print(bms.minCellNo); Serial.println(F(")"));
    Serial.print(F("Voltage Diff   : "));
    Serial.print(bms.maxCellVoltage - bms.minCellVoltage); Serial.println(F(" mV"));

    Serial.println(F("-----------------------------------------------------"));

    if (!gDataValid[IDX_92])
        Serial.println(F(">> (!) 0x92 미수신: 온도 극값은 이전 사이클 값"));
    Serial.print(F("Max Temp       : ")); Serial.print(bms.maxTemp);
    Serial.print(F(" C  (Sensor #")); Serial.print(bms.maxTempSensorNo); Serial.println(F(")"));
    Serial.print(F("Min Temp       : ")); Serial.print(bms.minTemp);
    Serial.print(F(" C  (Sensor #")); Serial.print(bms.minTempSensorNo); Serial.println(F(")"));

    Serial.println(F("-----------------------------------------------------"));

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
        }
    } else {
        Serial.println(F("Cell Voltages  : (no data)"));
    }

    Serial.println(F("-----------------------------------------------------"));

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
        }
    } else {
        Serial.println(F("Cell Temps     : (no data)"));
    }

    Serial.println(F("-----------------------------------------------------"));

    if (!gDataValid[IDX_98])
        Serial.println(F(">> (!) 0x98 미수신: 고장 상태는 이전 사이클 값"));
    Serial.print(F("Fault Status   : "));
    if (!bms.anyFault) {
        Serial.println(F("No Faults"));
    } else {
        Serial.println(F("!!! FAULT(S) DETECTED !!!"));
        printFaultStatus();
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

// ============================================================
//  printFaultStatus() - 0x98 고장 비트(byte0~6) 디코딩 출력
// ============================================================
void printFaultStatus() {
    // Byte 0 - 전압 고장
    if (bms.fault[0] & 0x01) Serial.println(F("  [ALARM] Cell over-voltage     Lv1"));
    if (bms.fault[0] & 0x02) Serial.println(F("  [PROT ] Cell over-voltage     Lv2"));
    if (bms.fault[0] & 0x04) Serial.println(F("  [ALARM] Cell under-voltage    Lv1"));
    if (bms.fault[0] & 0x08) Serial.println(F("  [PROT ] Cell under-voltage    Lv2"));
    if (bms.fault[0] & 0x10) Serial.println(F("  [ALARM] Pack over-voltage     Lv1"));
    if (bms.fault[0] & 0x20) Serial.println(F("  [PROT ] Pack over-voltage     Lv2"));
    if (bms.fault[0] & 0x40) Serial.println(F("  [ALARM] Pack under-voltage    Lv1"));
    if (bms.fault[0] & 0x80) Serial.println(F("  [PROT ] Pack under-voltage    Lv2"));

    // Byte 1 - 온도 고장
    if (bms.fault[1] & 0x01) Serial.println(F("  [ALARM] Charge temp high      Lv1"));
    if (bms.fault[1] & 0x02) Serial.println(F("  [PROT ] Charge temp high      Lv2"));
    if (bms.fault[1] & 0x04) Serial.println(F("  [ALARM] Charge temp low       Lv1"));
    if (bms.fault[1] & 0x08) Serial.println(F("  [PROT ] Charge temp low       Lv2"));
    if (bms.fault[1] & 0x10) Serial.println(F("  [ALARM] Discharge temp high   Lv1"));
    if (bms.fault[1] & 0x20) Serial.println(F("  [PROT ] Discharge temp high   Lv2"));
    if (bms.fault[1] & 0x40) Serial.println(F("  [ALARM] Discharge temp low    Lv1"));
    if (bms.fault[1] & 0x80) Serial.println(F("  [PROT ] Discharge temp low    Lv2"));

    // Byte 2 - 과전류 / SOC 고장
    if (bms.fault[2] & 0x01) Serial.println(F("  [ALARM] Charge overcurrent    Lv1"));
    if (bms.fault[2] & 0x02) Serial.println(F("  [PROT ] Charge overcurrent    Lv2"));
    if (bms.fault[2] & 0x04) Serial.println(F("  [ALARM] Discharge overcurrent Lv1"));
    if (bms.fault[2] & 0x08) Serial.println(F("  [PROT ] Discharge overcurrent Lv2"));
    if (bms.fault[2] & 0x10) Serial.println(F("  [ALARM] SOC high              Lv1"));
    if (bms.fault[2] & 0x20) Serial.println(F("  [PROT ] SOC high              Lv2"));
    if (bms.fault[2] & 0x40) Serial.println(F("  [ALARM] SOC low               Lv1"));
    if (bms.fault[2] & 0x80) Serial.println(F("  [PROT ] SOC low               Lv2"));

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

    // Byte 5 - 시스템 오류
    if (bms.fault[5] & 0x01) Serial.println(F("  [ERROR] AFE collect chip error"));
    if (bms.fault[5] & 0x02) Serial.println(F("  [ERROR] Voltage collect dropped"));
    if (bms.fault[5] & 0x04) Serial.println(F("  [ERROR] Cell temp sensor error"));
    if (bms.fault[5] & 0x08) Serial.println(F("  [ERROR] EEPROM error"));
    if (bms.fault[5] & 0x10) Serial.println(F("  [ERROR] RTC error"));
    if (bms.fault[5] & 0x20) Serial.println(F("  [ERROR] Precharge failure"));
    if (bms.fault[5] & 0x40) Serial.println(F("  [ERROR] Communication failure"));
    if (bms.fault[5] & 0x80) Serial.println(F("  [ERROR] Internal communication failure"));

    // Byte 6 - 보호 고장
    if (bms.fault[6] & 0x01) Serial.println(F("  [ERROR] Current module fault"));
    if (bms.fault[6] & 0x02) Serial.println(F("  [ERROR] Sum voltage detect fault"));
    if (bms.fault[6] & 0x04) Serial.println(F("  [PROT ] Short circuit protection"));
    if (bms.fault[6] & 0x08) Serial.println(F("  [PROT ] Low voltage forbidden charge"));
}
