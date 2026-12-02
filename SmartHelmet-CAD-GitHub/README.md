# SmartHelmet CAD Studio & Dual-MCU Safety System

KCs ABE 산업용 안전모 비파괴 모듈 설계를 위한 **웹 기반 3D/2D CAD · 배선 시뮬레이터**와 **Arduino Uno R3(헬멧) ↔ ATmega128 TPK-128V2.4(중앙 관제 보드) 이중 MCU 펌웨어** 통합 프로젝트입니다.

---

## 1. 프로젝트 구성

```
.
├── src/                               # React + Vite + Three.js + D3 웹 CAD 스튜디오
│   ├── scene/                         # 3D 안전모/센서/외피/ATmega128 보드 기하학 & 뷰포트
│   ├── components/                    # 2D KS 도면, 레고식 조립 매뉴얼, 배선 시뮬레이터, BOM, 16x16 체감온도 UI
│   └── engineering/                   # 무게중심/배터리/경보/음속 c(T)/16x16 Heat Index LUT 공학 엔진 & 단위 테스트
├── firmware/
│   ├── SmartHelmet_Arduino/           # 헬멧 부착용 Arduino Uno R3 스케치 (.ino)
│   └── SmartHelmet_ATmega128/         # 중앙 관제용 Microchip Studio 7.0 솔루션 (.atsln, .cproj, main.c, tpk_lcd8.h)
├── public/assets/aistudio/            # 실제 부품 및 시제품 참조 사진
└── .github/workflows/deploy-pages.yml # GitHub Pages 자동 빌드·배포 워크플로우
```

---

## 2. 주요 기능 요약

### ① 웹 CAD & 시뮬레이션 스튜디오 (`src/`)
- **3D 모델링 & 조립 뷰포트**: KCs ABE 안전모 모체, 탈부착 지오데식 폴리곤 외피(닫힘/반투명/열림), 폭발 분해도 슬라이더, 시네마틱 6챕터 프리젠테이션, 실시간 D3 텔레메트리 그래프.
- **2D 설계 도면 & 조립 매뉴얼**: KS 규격 4-뷰 정투상도(평면·정면·우측면·배면도), 치수선·BOM 테이블·SVG/PNG 다운로드, 6단계 레고식 조립 가이드.
- **인터랙티브 배선 시뮬레이터 & Dual-Sheet 회로도**: 부품 클릭 하이라이트, 단계별 결선 안내, 고장·충격·열축적 시나리오 Live 시뮬레이션, Sheet 01(Arduino Uno R3) / Sheet 02(ATmega128 TPK-128V2.4) 정밀 회로도 및 BOM.
- **펌웨어 코드 & 16×16 체감온도 탭**: 실제 `.ino` / `main.c` / `tpk_lcd8.h` 소스 열람·복사·다운로드 및 내/외부 온습도 슬라이더로 `HI_in >= HI_out + 3.0°C` 경보 실시간 검증.

### ② 스마트 안전모 (`Arduino Uno R3`)
- **상단 낙하물 감지 (`HC-SR04 #1`, `D2`/`D3`)**: 내부 DHT 기반 음속 `c(T) = 331.3 + 0.606 × T` 보정 적용 (기존 후방 초음파 #2 `D4`/`D5` 제거).
- **5방향 틈새 충격 감지 (`SW1~SW5`, `D6~D10`)**: 외피-모체 틈새를 활용한 앞/뒤/좌/우/정수리 5방향 충격 방향 판별.
- **단일 전면 적색 경고 LED (`D11`, `220Ω`) & 능동 부저 (`D13`)**: 기존 전면 녹색 LED(`D12`) 제거 후 직관적 적색 경보 단일화.
- **내부 온습도 (`DHT22`/`DHT11`, `A0`) + 확장 가스(`MQ-2`, `A1`)/소음(`KY-037`, `A2`)** 및 `9600bps` UART 패킷(`@T_in10,H_in10,dir,valid,falling,dist,gas\n`) 송신.

### ③ 중앙 관제 보드 (`ATmega128 TPK-128V2.4`, `14.7456MHz`)
- **포트 무충돌 설계 (수업 Ch 2~13 기반)**:
  - `PE0`/`PE1` (`UART0`): `UBRR0 = 95` (`9600bps`, 보레이트 오차 **0.0%**) 링버퍼 ISR 패킷 수신
  - `PA0~7` + `PC0~2` (`16×2 블루 LCD`, `tpk_lcd8.h` 8비트 병렬): 1행 상태/원인, 2행 `HI_in`/`HI_out` 또는 `DHT` 실시간 출력
  - `PD0~7` (`J20→J29`, Active-Low): 작업자 1~8번 녹색 LED 상태 매트릭스 (정상 점등, 위험/경고 점멸)
  - `PB0~7` + `PG0~3` (4자리 Common-Anode 7-Segment FND): 거리(`cm`) / 두부 온도(`°C`) / 골든타임(`MM.SS`) 모드 전환
  - `PE3` (`OC3A`) 온보드 부저 + `PE4~7` (`INT4~7`) 관제사 인터럽트 버튼(인지/음소거/FND 모드/이력 조회/테스트 경보)
  - `PF1` 외부 기준 `DHT22/11` (`Timer3` 1μs 펄스 측정) · `PF2` 외부 적색 경고등 · `PF4~7` JTAG 보존
- **16×16 체감온도 LUT (`PROGMEM` 512B)**: 온도 `25~40°C` × 습도 `25~100%` 테이블 보간 후 `HI_in >= HI_out + 3.0°C` 시 열사병 전조 경보 발생.
- **정밀 타이머 & EEPROM 로그**: `Timer0` CTC `1.000초` 골든타임 카운트업 및 내부 4KB EEPROM 안전 사고 이력 저장.

---

## 3. 로컬 실행 및 펌웨어 빌드 방법

### 웹 CAD 실행 (Node.js 20+ / 22 권장)
```bash
npm install --legacy-peer-deps
npm run dev
```

### 타입 검사 · 공학 단위 테스트 · 프로덕션 빌드
```bash
npm run lint
npx tsx --test src/engineering/*.test.ts
npm run build
```

### 펌웨어 컴파일 & 업로드
- **Arduino Uno R3**: Arduino IDE에서 `firmware/SmartHelmet_Arduino/SmartHelmet_Arduino.ino` 열기 (`DHT sensor library` 필요, 상단 `#define DHT_SENSOR_TYPE 22` 또는 `11` 선택).
- **ATmega128**: Microchip Studio 7.0에서 `firmware/SmartHelmet_ATmega128/SmartHelmet_ATmega128.atsln` 열기 (`F_CPU=14745600UL`).

---

## 4. GitHub Pages 배포
저장소 루트에 `.github/workflows/deploy-pages.yml`이 포함되어 있습니다. GitHub 리포지토리 `Settings → Pages → Source`를 **GitHub Actions**로 설정하고 `main` 브랜치에 push하면 자동 배포됩니다.
