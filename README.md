# LucidField — 개인 인이어 측정 기반 순수 선형(LTI) XTC & 4D 광학 헤드트래킹 VST3

**LucidField**는 스테레오 스피커에서 반대쪽 귀로 새어 들어가는 크로스토크(Crosstalk)를 **내 귀의 실제 인이어 측정값**으로 정밀 상쇄하는 Windows 64비트 VST3 플러그인 및 60–120 fps 광학 헤드트래킹 엔진입니다.

## 한눈에 보는 핵심 특징
- **센터(`L = R`) `0.000 dB` 순수 지연 · 100% 순수 선형(LTI):** 보컬·킥·중앙 악기는 어떤 EQ나 비선형 처리도 없이 순수 지연만 통과하며, 전 대역 고정 **`9.50 ms`**(`456샘플 @ 48 kHz`) 저지연을 유지합니다.
- **주파수 분리 무지연 프리-딜레이 복원 + 8192탭(171 ms) 저역 룸모드 꼬리 + 자연 상단 (`1.25 kHz`):** 저역(`< 350–600 Hz`) 사이드 필터는 `128샘플` 파면 정렬 룩어헤드 절단 없이 `8 ms` 전체 프리-딜레이와 `8192탭(171 ms)` 룸모드 상쇄 꼬리를 순수 인과 싱크 경로로 통과시키고, 중고역(`> 350–600 Hz`)만 기존 저역 전용 파면 정렬을 거치게 분리해 **`0.00 ms` 추가 지연(`9.50 ms` 유지)**으로 저역 분리도를 대폭 끌어올렸습니다. 상쇄는 `1.0–1.56 kHz`에서 부드럽게 끝나고, 그 위의 좌우 소리는 XTC를 끈 것과 똑같이 지나갑니다. 방 반사 비대칭 하한(`+6 / −9 dB`), `125–230 Hz` 저역 ITD 위상 정렬, 다중일 전 자세 불변 뱅크(`room-history.bin` v2), 무지연 증가 **`4×` 오버샘플 트루피크(`dBTP`) 리미터**를 결합했습니다.
- **원스톱 8자세 정밀 측정 + 자동 2차 폐루프 잔차 보정(`XTCR`) & `빠른 정면` (약 40초):** `[정밀 측정]` · `[빠른 정면]` · `[효과 확인]` 3탭으로 단순화하고 리클라이너·등받이 청취 인체공학(`1·5번 정면 = 편하게 기댄 영점`, `4번 바로 앉기`, `8번 책상`)을 반영했습니다. USB 인이어 마이크 직결 시 단일 세션 안에서 개루프 측정과 14.9초 2차 폐루프 잔차 보정(`XTCR`)을 끊김 없이 한 번에 완성합니다(기존 9자세·45초 스캔·단독 폐루프 WAV 파일 열기 100% 하위 호환).
- **외부 DLL 없는 4D 광학 헤드트래킹 (`LucidFieldTracker.exe`) & 3D 스위트스팟 코치:** Windows 기본 Media Foundation과 FaceAnalysis만으로 `가로(x) · 높이(y) · 앞뒤(z) · 고개 회전(yaw)` 4D 크리깅 보간과 32탭 카이저-싱크 파면 정렬을 수행합니다. 레이더에 `4 cm / 9 cm` 스위트스팟 음향 등고선과 앵커 지도를 표시하고, 레이더·트레이 툴팁에서 실시간 착석 안내(`스위트스팟 정중앙`, `뒤로 5 cm`)를 제공합니다.
- **내 방 음향 X-Ray 진단기 (`방 진단` · `반사 ETC` / `룸 커브`) & 실시간 음장 레이더 HUD (`분리도` 통합):** 별도 재측정 없이 `150–450 ms` 귀 측정 응답에서 직접음 비(DRR)·좌우 비대칭·초기 반사체 타임라인(ETC)·저역 룸 커브(450 ms 가변 창)·룸모드·다중일 방 변화를 자동 추출하고, 흡음·좌석 정렬 적용 시 XTC 분리도 개선 폭을 실측 교차검증으로 미리 계산해 줍니다(순수 LTI 투명성 유지를 위해 룸 커브는 오디오 신호를 변경하지 않는 진단 뷰로 제공됩니다). 방을 바꾸기 전과 뒤를 겹쳐 보는 `비교`, 스피커별 `20 Hz–16 kHz` 룸 커브, 3대역 잔향, 반사면 위치 추정, REW 파일 내보내기도 있습니다. 기본 **`분리도`** 화면에서는 상단 3대역 실측/예측 크로스토크 캔슬(음수 dB) 아래에 실시간 ±90° 바이노럴 음장 아크 레이더와 머리 위치 연동 대역별 실효 분리도 HUD를 배치해, 우측 3D 헤드트래킹 레이더(`위치`)와 나란히 한눈에 확인할 수 있습니다.
- **좌·우 독립 이어마이크 칼리브레이션 (선택 적용, 기본 미적용):** `EarEqual`·`REW`·`Dayton`·`FRD`·`CSV` 등 표준 칼리브레이션 파일을 왼쪽(L)·오른쪽(R) 각각 독립적으로 불러오거나 해제할 수 있습니다. 캡슐 간 감도·저역 비대칭을 최소위상 역필터(사전 링잉 `< −40 dB`, 채널 스왑 판정 이후 적용)로 정밀 보정해 실제 귀 크로스토크 캔슬과 방 진단·룸 커브 정확도를 끌어올리며, `XTCM` 해시 추적으로 이중 보정과 다중일 이력(`XTRH v3`) 혼합을 원천 차단합니다.
- **`역위상 보호` (옵트인, 기본 OFF):** 일반 스테레오·바이노럴·클래식 데카트리·ORTF/AB 녹음은 `0.000` 무손실로 통과시키면서, 인위적으로 극성을 뒤집은 역위상(`L ≈ −R`) 음원의 저음 뭉침과 귀 압박만 완화합니다.

## 빠른 시작 (Release ZIP 설치)
1. [Releases](https://github.com/bearcatinthebush/LucidField/releases)에서 최신 `LucidField-v*-win64.zip`을 내려받아 압축을 풉니다.
2. 환경에 맞는 PowerShell 설치 스크립트를 실행합니다:
   - **Equalizer APO-XT (사용자 폴더, 관리자 권한 불필요):** `powershell -ExecutionPolicy Bypass -File deploy_eqapo.ps1`
   - **일반 Equalizer APO (Program Files, 관리자 권한):** `powershell -ExecutionPolicy Bypass -File install_eqapo.ps1`
   - **DAW (일반 VST3 호스트):** `powershell -ExecutionPolicy Bypass -File install.ps1` *(시스템 폴더 설치는 `-System` 추가)*
3. Equalizer APO 또는 DAW에서 `LucidField`를 열고 **[귀 측정]** 으로 내 귀 응답을 잰 뒤 적용하면 XTC가 켜집니다. *(내 귀 측정 파일이 없으면 안전하게 바이패스됩니다.)*

---

## 2027-01-02 업데이트 (`v1.19.7` · 43차 정밀 검수 13건 하드닝 · 리클라이너 광학 폭주 자동 치유 · 의자 안내·음장 호 보정)
8·9자세 실측 정면/이산 자세의 소리는 `v1.19.6`과 같습니다(실제 귀 파일로 오프라인 비교: 헤드트래킹 끔·켬 모두 표본까지 비트 동일).
- **리클라이너 기립 `rawFaceW` 팽창 광학 폭주 차단 및 라이브 자동 치유 (`Source/Measure.h`, `Source/HeadTrackBridge.h`, `Source/EarProfiles.h`, `tools/xtc_tracker.cpp`):** 기대어 정면 측정 후 상체를 일으킬 때 얼굴 검출 폭이 계단식으로 커지며 `lens_tan_hfov2`·`lens_k1`·`camera_dist_cm`·`face_depth_scale`이 연쇄 왜곡되던 문제를 원천 차단하고, 이미 오염된 `LucidField-headtrack.cfg`·프로필·`LucidField-seat-zero.txt`는 재측정 없이 기동 시 자동 복구됩니다.
- **한글 Windows 계정 업데이터·트래커·프리릴리스 안전성 (`Source/AppUpdater.h`, `tools/xtc_tracker.cpp`, `install_eqapo.ps1`, `install.ps1`):** UTF-8 경로 왕복 변환 예외와 CP949 한글 `Include:` 크래시·1행 BOM 누락·`prerelease`/`draft` 상태 오염을 차단하고, UAC 승격 인자의 후행 백슬래시 이스케이프와 승격 `ProgramData` ACL 복구를 정리했습니다.
- **실시간 엔진·방 지도·파서·오디오·CLI 하드닝 (`Source/DynamicConvolver.h`, `Source/RoomXRay.h`, `Source/XtcDesign.h`, `Source/PluginProcessor.cpp`, `tools/RoomKeeper.h`, `Source/MeasureAudio.cpp`, `tools/xtc_measure.cpp`, `CMakeLists.txt`):** 홀짝 seqlock 포즈 스냅샷과 단조 `weightPoseSeq` 가중치 경합 방지, `352.8/384 kHz` `RoomXRay` 힙 안전성 및 radix-2 `nBins` 검증, 45초 스캔·가상 Z·레거시 5자세 `1.0–11 kHz` 음색 보정 순서 정합, `GFC3` 빠른 시작 캐시 보전 및 A/B 중 2인 감지 유지, `RoomKeeper` v3 `originId` 방 지도 보존, 루프백 분리·다채널 캡처·CLI `analyze --base`·`ExitProcess` 스레드 정리(`CMakeLists.txt` JUCE 패치)를 반영했습니다.
- **측정 완료 안내 및 분리도 음장 호 보정 (`Source/MeasurePanel.cpp`, `Source/PluginEditor.*`):** 의자 표시 안내를 회전 오차가 없는 **`의자 다리 끝 자리에 표시해 두세요. 3 cm만 밀려도 얕아져요.`**로 다듬고 최소 창에서 자동 양보(`minor`)되게 했습니다. 분리도 화면의 청록 음장 호는 실측 핵심 대역(`250–1 kHz`) 기준으로 그리며 도움말의 `±90°까지` 오기를 바로잡았습니다.

## 2027-01-02 업데이트 (`v1.19.6` · 측정 적용 후 의자 자리 표시 안내)
소리는 `v1.19.5`와 같습니다(실제 귀 파일로 오프라인 비교: 헤드트래킹을 끄면 표본까지 비트 동일, 켜면 같은 판을 두 번 돌릴 때 나는 차이 이내).
- **의자 다리 끝 자리 표시 안내 (`Source/MeasurePanel.cpp`):** 실제 귀 녹음 분석 결과, 며칠 뒤 크로스토크 제거가 얕아지는 주된 까닭은 날짜 경과가 아니라 청취 의자의 앞뒤 자리 변화(1 cm당 약 0.6 dB, 3 cm 이내 유지 시 깊이가 오래 남음)였습니다. 정밀 측정이나 빠른 정면을 적용한 완료 화면에 `의자 다리 끝 자리에 표시해 두세요. 3 cm만 밀려도 얕아져요.` 안내를 추가했습니다(2차 보정·연속 스캔 제외).

## 2027-01-02 업데이트 (`v1.19.5` · 스피커 거리 숫자를 화면에서 뺌)
소리는 `v1.19.4`와 같습니다(실제 귀 파일로 오프라인 비교: 헤드트래킹을 끄면 표본까지 비트 동일, 켜면 같은 판을 두 번 돌릴 때 나는 차이 이내).
- **스피커 거리를 숫자로 적지 않습니다 (`Source/MeasurePanel.cpp`, `Source/PluginEditor.cpp`, `Source/Measure.h`):** 소리는 귀에서 녹음한 응답으로만 만들므로 거리가 필요 없습니다. 측정한 자리에서는 거리를 1.7–2.3 m로 바꿔 넣어도 나오는 소리가 같고, 머리를 움직였을 때도 0.1 dB보다 작게 달라집니다. 반면 한 번의 측정으로 어림한 거리는 수십 cm까지 틀릴 수 있어서(`v1.19.0`에서 정밀해졌다고 적은 것은 지나친 말이었습니다), 측정 기록과 `위치` 화면에는 스피커 각도만 적습니다. 어림한 거리는 안에서만 씁니다.
- **방 진단의 길이는 "약"으로 (`Source/PluginEditor.cpp`):** 반사가 생기는 자리는 그 어림 거리로 셈하므로 `약 190 cm`처럼 10 cm 단위로 적습니다. 두 스피커의 도착 시간으로 바로 잰 좌석 편차는 전처럼 0.1 cm까지 적습니다.
- **가장 작은 창 (`Source/MeasurePanel.*`):** 측정 결과의 안내가 많을 때 마지막 줄이 버튼 뒤로 숨던 것을 고쳤습니다.

## 2027-01-02 업데이트 (`v1.19.4` · 42차 전수 검수 12건 하드닝 · 런타임·트래커·측정·파서 안정화)
소리는 `v1.19.3`과 같습니다(실제 귀 파일로 오프라인 비교: 헤드트래킹 끔·켬 모두 표본까지 비트 동일).
- **오디오 스레드 뱅크 전환 무잠금 안전성 (`Source/DynamicConvolver.h`):** 3개 콘볼버 뱅크를 한꺼번에 바꿀 때 후보 슬롯을 `audioCandBank`로 따로 고정해 현재 재생 슬롯(`audioReadingBank`)이 잠깐이라도 풀리지 않도록 했고, 스테이징 도중 머리 자세가 바뀌어도 커밋 시점에 가중치를 재동기화합니다.
- **트래커 종료·뮤텍스·방 캐시 안전성 (`tools/xtc_tracker.cpp`, `tools/RoomAnchor.h`, `tools/RoomKeeper.h`):** 웹캠 감시자(`PictureWatch`) 종료 시 콜백이 실행 중일 때의 댕글링 참조를 막고, 프로세스 비정상 종료 뒤 `WAIT_ABANDONED` 뮤텍스를 정상 인계받으며, 모든 COM/WinRT/Media Foundation 객체가 `MFShutdown()` 이전에 안전하게 정리되도록 스코프를 분리했습니다. `LucidField-room.bin` 읽기 시 회전행렬 행렬식·유한성·좌표 범위를 검증합니다.
- **프로세서·편집기·측정 패널 안정화 (`Source/PluginProcessor.*`, `Source/PluginEditor.cpp`, `Source/MeasurePanel.*`):**
  - 플러그인 종료 시 스레드 강제 종료(`TerminateThread`)와 불필요한 2초 대기 없이 네이티브 핸들로 깔끔하게 종료되며, `processBlock`이 멈춰 있는 편집기·대기 상태에서도 `RoomVisionBlock`(2인 감지·방 시각 지문)을 백그라운드에서 주기 갱신합니다.
  - `빠른 정면` 적용·새 프로필 저장 시 측정 파일(`ears.xtch`)의 저장 거리(`autoDistCm`/`poseDistCm`)가 활성 거리와 어긋나지 않게 자동 동기화하고, 이전 자세 필터를 못 이어 쓸 때의 사전·사후 경고를 빠짐없이 표시합니다. 녹음기 탐색 백그라운드 작업도 `runPinned`와 타이머 폴링으로 통합해 DLL 언로드 안전성을 높였습니다.
  - 효과 확인 기록(`verify-records.txt`)과 연속 스캔 궤적(`saveScanTrajectory`/`loadScanTrajectory`)이 소수점 쉼표 로케일에서도 깨지지 않게 입출력합니다.
- **측정·폐루프·파서·설치 스크립트·CLI (`Source/Measure.h`, `Source/ClosedLoop.h`, `Source/XtcDesign.h`, `Source/AppUpdater.h`, `Source/HeadTrackBridge.h`, `Source/EngineBridge.h`, `install_eqapo.ps1`, `tools/xtc_measure.cpp`, `tools/loopback_check.cpp`):**
  - 저샘플레이트(`16 kHz`) 스윕의 나이퀴스트 에일리어싱 방지 페이드, 비정상 샘플레이트(`NaN`/`Inf`/`>1 MHz`)·빈 채널·취소 플래그 즉시 검사, 2차 폐루프 `reClamp` 멱등성 수정, 다중일 이력(`XTRH`)의 `preLF05` 플래그 보존 및 `NaN` 차단을 넣었습니다.
  - 깃허브 릴리스 JSON 닫힘 괄호 검증, `< 22 B` ZIP 거부, 숫자 파서(`readNumber`/`readFloat`) 후행 문자·`+-`·오버플로 엄격 거부, 손상된 `.xtch` 트레일러(`XTCF`/`XTPM`/`XTPG`/`XTCR`/`XTCE`) 및 `fitDifference`/`fitLong` 방어, NTP 시계 역행 시 `EngineBridge` 복구, `install_eqapo.ps1` `Audiosrv` 30초 재시작 확인 루프, `xtc_measure` `--help`/미지정 옵션 사전 거부와 `loopback_check` COM 정리·버퍼 패딩을 보강했습니다.

## 2027-01-02 업데이트 (`v1.19.3` · 둘째 점검 수정: 멈춘 웹캠 · 메모리 · 남은 옛 파일)
소리는 `v1.19.2`와 같습니다(실제 귀 파일로 오프라인 비교: 헤드트래킹을 끄면 표본까지 비트 동일, 켜면 같은 판을 두 번 돌릴 때 나는 차이 이내).
- **웹캠이 말없이 멈출 때 (`tools/xtc_tracker.cpp`):** 웹캠이 그림도 오류도 보내지 않으면 추적이 영영 서 있었습니다. 이제 5초(첫 그림은 10초) 뒤에 스스로 빠져나와 다시 엽니다. 추적 프로그램 자체가 멈추면 15초 뒤에 새로 켜진 것이 자리를 넘겨받습니다.
- **창을 여닫을 때 메모리 (`Source/Look.h`):** 창을 열 때마다 글꼴을 새로 읽어 약 0.9 MB씩 쌓이던 것을 고쳤습니다.
- **남은 옛 파일 (`deploy_eqapo.ps1`, `Source/AppUpdater.h`):** 설치할 때 쓰던 중이라 임시 폴더에 남은 옛 버전을 다음 설치나 시작 때 지웁니다.
- **너무 낮은 샘플레이트 (`Source/Measure.h`, `Source/XtcDesign.h`):** 16 kHz보다 낮은 녹음은 계산이 몇 시간씩 걸려서, 이제 바로 알려 주고 받지 않습니다.
- **망가진 입력:** 업데이트를 물었을 때 깃허브가 깨진 답을 주면 끝없이 읽던 것(`Source/AppUpdater.h`), 측정 자세 기록에 터무니없이 큰 수가 있으면 그대로 받던 것(`Source/HeadTrackBridge.h`)을 고쳤습니다.
- **화면 읽기 프로그램 (`CMakeLists.txt`):** 다른 프로그램이 창을 읽는 동안 창을 닫으면 JUCE가 이미 없어진 것을 만질 수 있던 곳을, 지을 때 고쳐서 씁니다.

## 2027-01-01 업데이트 (`v1.19.2` · 전수 점검 수정: 귀 측정 · 안내 글 · 다른 PC에서의 실행)
소리는 `v1.19.1`과 같습니다(실제 귀 파일 기준 헤드트래킹 끔·켬 모두 오프라인 출력이 표본까지 비트 동일).
- **귀 측정 (`Source/MeasurePanel.cpp`, `Source/Measure.h`, `tools/xtc_tracker.cpp`):**
  - 마지막 2차 보정(약 15초) 중에 멈춰도 앞에서 다 잰 결과를 버리지 않습니다. 계산 중에 멈추면 녹음을 이어서 열 수 있습니다.
  - 마이크 보정이나 녹음 방식이 지난 측정과 달라서 `빠른 정면`에 움직임 필터를 이어 쓸 수 없을 때, 재기 전과 잰 뒤에 알려 줍니다. 전에는 말없이 빠졌습니다.
  - 저장만 실패했을 때 `재지 못했어요`라고 하지 않습니다. 디스크가 꽉 차서 파일이 덜 적힌 것도 알아챕니다.
  - 재는 동안에는 트레이에서 영점과 헤드트래킹을 바꿀 수 없습니다.
  - 걸리는 시간을 실제에 맞췄습니다(정밀 측정 약 3분 10초, 빠른 정면 약 40초).
  - `녹음 파일 열기`가 네트워크 드라이브를 뒤지느라 창을 멈추지 않습니다.
- **안내 글 (`Source/PluginEditor.cpp`, `tools/xtc_tracker.cpp`):** 지금 있는 곳처럼 읽히던 `왼쪽 5 cm`를 `정중앙까지 왼쪽으로 5 cm`로 바꿨습니다. `입체 체감음`은 앞 스피커에서 나는 소리라서 `머리 뒤쪽`이라는 말을 뺐습니다.
- **다른 PC에서 생기던 문제:**
  - Visual C++ 런타임(`MSVCP140.dll`)이 오래됐거나 없는 PC에서 켜자마자 죽거나 열리지 않던 문제를 고쳤습니다. 이제 따로 설치할 것이 없습니다 (`CMakeLists.txt`).
  - 웹캠이 두 대일 때, 고른 웹캠이 없으면 다른 웹캠을 대신 열지 않고 기다립니다 (`tools/xtc_tracker.cpp`).
  - 4:3 웹캠에서 앉은 높이를 4분의 1만큼 작게 세던 것을 고쳤습니다 (`Source/PluginProcessor.cpp`).
  - 소수점을 쉼표로 쓰는 나라에서도 설정과 마이크 보정 파일을 바르게 읽고 씁니다 (`Source/HeadTrackBridge.h`, `Source/EarProfiles.h`, `Source/MicCalibration.h`).
  - `deploy_eqapo.ps1`이 옛 한글 방식(CP949)으로 저장된 `config.txt`의 다른 글자를 건드리지 않습니다.
  - 관리자 권한 업데이트 뒤에 윈도우 오디오가 켜질 때까지 다시 켭니다 (`Source/AppUpdater.h`).
- **시험:** 가상의 방에서 귀 측정 화면을 처음부터 끝까지 돌리는 시험(`tests/panel_take_test.cpp`)을 더했고, 빌드할 때마다 배포 파일이 Visual C++ 런타임을 찾지 않는지 확인합니다.

## 2027-01-01 업데이트 (`v1.19.1` · 프로필 목록 보호 · 닫을 때 멈춤 방지)
소리는 `v1.19.0`과 같습니다(실제 귀 파일 기준 헤드트래킹 끔·켬 모두 오프라인 출력이 표본까지 비트 동일).
- **프로필 목록 보호 (`Source/EarProfiles.h`, `Source/HeadTrackBridge.h`, `Source/PluginProcessor.cpp`):** 프로필 목록(`profiles/index.txt`)을 다른 프로그램이 붙잡고 있거나 정전 등으로 목록이 깨졌을 때, 다른 사람의 귀 측정이 지워지거나 덮어써질 수 있던 문제를 고쳤습니다.
  - 목록을 읽지 못하는 동안에는 프로필을 새로 만들거나 바꾸지 않습니다. 더 새 버전이 쓴 목록도 건드리지 않습니다.
  - 깨지거나 사라진 목록은 프로필 폴더에서 다시 만듭니다. 이름은 읽을 수 있는 만큼 되살리고, 나머지는 `기본`, `기본 2`처럼 붙입니다.
  - 지금 쓰는 측정이 누구 것인지 확실하지 않으면 새 프로필로 따로 보관합니다.
  - 새 목록이 디스크에 다 적힌 뒤에 옛 목록을 바꿉니다.
- **닫을 때 멈춤 방지 (`Source/PluginProcessor.cpp`):** 플러그인을 닫거나 다시 읽을 때 필터 계산이 2초를 넘기면 계산 흐름을 강제로 끝내던 것을 없애고, 끝날 때까지 기다리게 했습니다. 강제로 끝난 흐름이 쥐고 있던 잠금은 풀리지 않아서, 드물게 플러그인을 쓰는 프로그램이 통째로 멈출 수 있었습니다.
- **시험 (`tests/robust_test.h`, `tests/processor_test.cpp`):** 목록이 잠긴 경우·깨진 경우·사라진 경우·새 버전의 목록, 계산 중에 닫는 경우에 대한 회귀 시험을 더했습니다. 컴퓨터가 바쁠 때 가끔 실패하던 측정 표시 시험은 기다리는 시간을 늘렸습니다.

## 2027-01-01 업데이트 (`v1.19.0` · 스피커 거리 정밀 추정 · 업데이터 보안 강화 · 전수 안정화)
소리는 `v1.18.0`과 같습니다(실제 귀 파일 기준 헤드트래킹 끔·켬 모두 오프라인 출력이 표본까지 비트 동일).
- **스피커까지 거리 정밀 추정 (`Source/Measure.h`, `Source/HeadTrackBridge.h`, `Source/EarProfiles.h`, `Source/MeasurePanel.*`):** 고개를 숙인 자세·책상·기대기 자세에서 직접음 양귀 시각차가 늘어나는 비율(머리 회절 효과 포함)로 스피커 거리를 구하고, 같은 자리의 여러 측정을 무게별로 누적 평균합니다. 빠른 정면(`quickFront2`)에서 자리가 옮겨졌거나 스피커를 옮긴 경우를 감지해 갱신·초기화하며, 프로필과 설정에 거리의 무게와 기준 시각차를 함께 저장합니다.
- **자동 업데이트 보안·안정성 강화 (`Source/AppUpdater.h`, `Source/PluginEditor.*`, `tools/xtc_tracker.cpp`, `deploy_eqapo.ps1`, `install.ps1`, `install_eqapo.ps1`):** 업데이트 상태와 임시 폴더를 사용자 전용 권한의 `%LOCALAPPDATA%\LucidField\updater\`로 옮기고, 공식 저장소 릴리스 주소·ZIP 목록 사전 검사·실행 직전 SHA-256 재검증·재파스 포인트 거부·단일 잠금(편집기/트래커 충돌 방지)·권한 강등 실패 시 트래커 실행 중단(`CreateEnvironmentBlock` 적용)을 넣었습니다. 이전 번들은 되돌리기용 직전 1개만 남기고 자동 정리합니다.
- **DSP·프로필·측정·도구·편집기 전수 안정화 (`Source/DynamicConvolver.h`, `Source/PluginProcessor.cpp`, `Source/EarProfiles.h`, `Source/XtcDesign.h`, `Source/ClosedLoop.h`, `Source/MeasureAudio.cpp`, `tools/LoopbackTask.h`, `tools/xtc_measure.cpp`):**
  - 2·3-콘볼버 뱅크 전환을 무대기 원자적으로 맞추고, `Equalizer APO Editor.exe` 65,536표본 분석 블록의 내부 작업 버퍼를 4,096표본 청크로 최적화해 분석 처리 시간을 대폭 단축했습니다(`audiodg.exe` 재생 경로는 불변).
  - 손상된 귀 파일·WAV·캐시(v3 FNV-1a 체크섬) 거부, 공유 메모리·프로필 잠금 순서와 실패 시 롤백 완결, 로케일(소수점 쉼표) 독립 파싱, 녹음 감지기 즉시 취소, `loopback_check`·`xtc_measure` 인자 검증을 강화하고 회귀·UI(`WordBoxes`)·설치 스크립트 자동 시험을 추가했습니다.

## 2026-12-31 업데이트 (`v1.18.0` · 방 진단: 비교 · 좌우 룸 커브 · 3대역 잔향 · 반사면 위치 · 내보내기)
소리는 `v1.17.0`과 같습니다(헤드트래킹을 끄고 비교해 출력이 비트까지 같음). 방 점수를 매기는 방법도 그대로입니다. 새 숫자와 곡선은 이미 잰 귀 측정에서 계산합니다(방을 바꾼 뒤를 비교할 때만 한 번 더 재면 됩니다).
- **`비교` (`Source/RoomXRay.h`, `Source/PluginProcessor.*`, `Source/PluginEditor.*`):** 저장해 둔 기준이나 바로 앞 측정을 지금 측정 뒤에 점선으로 겹치고, 숫자마다 달라진 만큼을 적습니다. 비교하는 동안은 두 측정을 각각 잰 자리에서, 다른 날과 섞지 않고 그립니다.
  - 방을 바꾸기 전에 `저장` → `현재 상태를 기준(Before)으로 저장`을 한 번 눌러 두세요. 배치가 많이 달라진 채로 다시 재면 측정 이력(`room-history.bin`)이 비워져서, 저장해 둔 기준이 없으면 비교할 것이 남지 않습니다. 기준은 `LucidField-room-baseline.bin`(약 4 KB)에 따로 둡니다.
- **좌우 룸 커브 (`Source/RoomEqEngine.h`):** `룸 커브` 아래의 `합산` · `L·R` · `L−R` · `16k`로 왼쪽과 오른쪽 스피커를 따로, `16 kHz`까지 봅니다. `1.5 kHz` 위에는 귀 자체의 울림이 들어 있어서, 곡선의 높낮이가 스피커의 음색은 아닙니다.
- **3대역 잔향:** 잔향 시간(`T15`)을 `125–350` / `350–1k` / `1–4k Hz`로 나눠 적습니다. 방 점수는 전과 같은 값을 씁니다.
- **반사면 위치:** `주요 반사`의 줄에 마우스를 올리면 그 소리가 튄 면이 어디쯤인지 cm로 알려 줍니다. 평평한 면에서 한 번 튀었다고 보고 셈한 추정치입니다. 두 번 튄 소리이거나 종류(옆벽, 천장·바닥, 뒷벽)를 잘못 골랐으면 맞지 않습니다. `앞쪽 면·천장·바닥`은 늦게 온 시간만으로는 셋을 가릴 수 없어서 함께 적습니다. 그 줄의 cm는 천장이나 바닥일 때의 값입니다.
- **`저장`:** 기준 저장과 지우기, 진단 요약 복사, REW에서 읽는 글 파일(`_L` · `_R` · `_Avg`) 내보내기.
- 작은 창에서 점수 줄이 잘리던 것과, `10 kHz` 위의 주파수가 `13.2796 kHz`처럼 길게 나오던 것을 고쳤습니다.

## 2026-12-31 업데이트 (`v1.17.0` · 고역 위상 확장 제거)
- **`고역 위상 확장 (1.25–5.2 kHz)`을 통째로 뺐습니다** (필터 설계, 2차 보정, 머리를 따라가는 고역 표, 메뉴, 트레이 항목). `1.56 kHz` 위의 좌우 소리는 이제 XTC를 끈 것과 똑같이 지나갑니다.
  - 까닭: 귀 녹음 14벌로 계산하니 잰 지 `30시간`이 넘으면 이 기능이 `1.25–1.6 kHz` 분리를 오히려 얕게 했고(평균 `4.6 dB`, 뺀 뒤 `5.6 dB`), XTC를 켰을 때와 껐을 때의 음색 차이(`1–5 kHz`)를 거의 두 배로 키웠습니다(`0.79 dB`, 뺀 뒤 `0.43 dB`).
  - 대신 재고 나서 `30분` 안에는 `1.25–1.6 kHz` 분리가 전보다 얕습니다(`9.5 → 4.6 dB`). `1 kHz` 아래는 그대로입니다.
- **예전 귀 측정 파일은 그대로 쓸 수 있습니다.** 파일에 든 2차 보정(`XTCR`)은 `1 kHz` 아래에서 전과 같이 쓰고, 그 위로는 서서히 줄여 `1.56 kHz`부터는 쓰지 않습니다.
- 이 기능을 켜고 잰 `효과 확인` 결과는 다른 소리를 잰 것이라 화면에 보이지 않습니다. 다시 재기 전까지는 예측값이 보입니다.
- 트레이 메뉴에 남아 있던 `초정밀 저역 (지연 13.5 ms)` 항목도 지웠습니다. 기능은 `v1.16.0`에서 이미 빠져서 눌러도 아무 일도 하지 않았습니다.
- `방 진단`의 `예상 개선 · 고역`도 이 기능을 빼고 계산합니다. 전에는 지운 기능까지 넣어 셈해서 개선 폭이 실제보다 크게 보였습니다. 소리는 그대로입니다.

## 2026-12-31 업데이트 (`v1.17.0` · 스피커 각도와 웹캠 배율을 한 짝으로 · 막 잰 귀에는 예전 측정을 섞지 않기)
- **스피커 각도와 웹캠 배율은 한 짝 (`Source/Measure.h` `solvePlacement`, `Source/XtcDesign.h`, `Source/HeadTrackBridge.h`, `Source/EarProfiles.h`, `Source/MeasurePanel.cpp`):**
  - 옆으로 움직일 때 소리가 머리를 맞게 따라가려면 `배율 × sin(각도)`가 맞아야 합니다. 이제 귀를 재면 둘을 함께 풀고, 옆으로 옮긴 자세로 알 수 없으면 둘 다 쓰던 값을 그대로 둡니다. 전에는 한쪽만 바뀌거나, 적용한 뒤 자동 고침(`40-1`)이 배율만 되돌려 짝이 깨지기도 했습니다.
  - 같은 녹음은 앞에 무엇을 썼든 같은 답이 나옵니다(실제 녹음 9개를 여섯 번씩 이어 풀어 `배율 × sin(각도)` 변화 `0.2 %` 이하).
- **막 잰 귀에는 예전 측정을 섞지 않음:** 방이 달라 보이면 곧바로 예전 측정을 `75 %` 섞던 규칙을 뺐습니다. 섞는 몫은 측정하고 지난 시간으로만 정합니다(6시간까지 0, 18시간부터 전부, 방이 그대로 보이면 `35 %`까지).

## 2026-12-30 업데이트 (`v1.17.0` · 머리가 멈출 때의 제동 · 방 모습 지문 · 2인 청취 자동 완화)
- **머리가 멈출 때의 제동 (`tools/xtc_tracker.cpp`):** 머리 움직임을 앞질러 예측할 때 가속도도 봅니다. 돌기 시작할 때 덜 늦고 멈출 때 덜 지나칩니다. 가만히 있을 때와 값이 튈 때는 쓰지 않습니다.
- **방 모습 지문 (`tools/RoomKeeper.h`, `Source/Measure.h`):** 웹캠에 보이는 방을 숫자 32개로 줄여 측정 이력(`room-history.bin`)에 함께 적습니다. **영상은 저장하지 않습니다.** 방이 그대로 보이면 예전 측정을 덜 섞고, 모습이 뚜렷이 다른 날의 측정은 섞지 않습니다.
- **2인 청취 자동 완화 (기본 꺼짐):** 설정 메뉴에서 켜면, 웹캠에 두 사람이 함께 잡히는 동안 XTC의 세기를 `30 %`로 줄입니다.

## 2026-12-30 주요 업데이트 (`v1.16.0` · 5대 XTC 소프트웨어 업그레이드 · 41차 정밀 검수 반영 · 초정밀 저역 모드 정리)
- **5대 XTC 엔진 소프트웨어 업그레이드 (`Source/XtcDesign.h`, `Source/ClosedLoop.h`, `Source/DynamicConvolver.h`, `Source/HeadTrackBridge.h`, `tools/xtc_tracker.cpp`):**
  - **직접음(`0–6 ms`) 고역 크기·위상 동시 확장 (`1.25–4.8 kHz`):** 귀별 코히런스가 검증된 구간에서 기존 위상 보정에 부드러운 직접음 크기 보정(`highBandDirectMag`, `3.2–4.8 kHz` 연속 페이드)을 결합해 고역 XTC 분리도와 정위 선명도를 끌어올렸습니다.
  - **초기 반사 서브밴드 강화 · 이중 창(`6 ms + 60 ms`) 2차 폐루프 ILC · 4D Z-포즈 & `HighPhaseTable` 확장 · 적응형 1-Euro 트래킹:** 오프센터(`±600 µs`) 및 전후(Z) 이동 시 고역 분리도 유지력과 2차 폐루프(`XTCR`) 고역 수렴 정확도를 함께 개선했습니다.
- **41차 정밀 검수 5건 전수 반영 (`41-1`~`41-5` · `Source/XtcDesign.h`, `Source/MeasurePanel.cpp`, `Source/Measure.h`, `Source/ClosedLoop.h`):**
  - **`41-1` `matchSideTone` 경계 안전화 및 `1004 Hz` 단차 제거:** C++17 `std::clamp` 하한/상한 역전(UB)과 `1004 Hz` `-2.55 dB` 계단 낙차를 연속 포락선 및 `3.2–4.8 kHz` 페이드로 해소했습니다.
  - **`41-2` `HighPhaseTable` 정면(`Center`) V-점프 제거:** 하드 `±2.8 dB` 클램프를 연속 `envCap`과 방향성 무해 경계로 교체해 정면 인접 슬롯 간 불연속을 없앴습니다.
  - **`41-3` `MeasurePanel` 2패스 광학 보정 렌즈 보존:** 광각/협각 기하 재계산 후 2패스 `applyOpticalPoseCalibration`에 실제 촬영 시점 렌즈 파라미터를 전달해 `lensCalibrated` 초기화를 방지했습니다.
  - **`41-4` `Measure.h` `LF04`/`LF05` 위상 이중 적용 차단 & `384 kHz` `XTCR` 확장:** `cachedPreLF04` 판별 분리로 `bassLeadPhasor` 이중 적용을 막고 `XTCR` `rBins` 상한을 `131073`으로 확장했습니다.
  - **`41-5` 2차 폐루프 고역 정합성 보강:** `RuntimeDesignOpts::highBandDirectMag` 연동, `XTCR` 활성 시 `4.2 dB` 고역 헤드룸 부여, 검증된 고역 이득 15% 가중 평가를 반영했습니다.
- **초정밀 저역(`13.5 ms`) 모드 제거 (`Source/PluginEditor.cpp`, `Source/PluginProcessor.*`, `Source/EngineBridge.h`, `Source/MeasurePanel.cpp`):**
  - 메뉴의 `초정밀 저역 (지연 13.5 ms)` 옵션과 관련 플래그(`LucidField-deepbass.flag`)·브리지 비트를 제거하고 전 구간 고정 **`9.50 ms` (`456샘플 @ 48 kHz`)** 저지연 경로로 단순화했습니다(기존 `[효과 확인]` 기록 파일 100% 하위 호환).

## 2026-12-30 주요 업데이트 (`v1.15.0` · 좌·우 독립 이어마이크 칼리브레이션 · 룸 커브 v2 · 음수 크로스토크 dB 통일 · 39·40차 정밀 검수 반영)
- **좌·우 독립 이어마이크 칼리브레이션 (`Source/MicCalibration.h`, `Source/Measure.h`, `Source/ClosedLoop.h`, `Source/PluginProcessor.*`, `Source/PluginEditor.*`, `Source/MeasurePanel.*`):**
  - 기본값은 **미적용(빈 상태)**이며, 프로필 메뉴 또는 `[귀 측정] → [마이크 보정]`에서 왼쪽(L)·오른쪽(R) 칼리브레이션 파일(`.cal / .txt / .frd / .csv`)을 각각 독립 등록·교체·해제할 수 있습니다.
  - 좌·우 캡슐 간 페어 감도 오프셋을 보존한 인과 최소위상 역필터(사전 링잉 `< −40 dB`)를 L/R 채널 스왑 판정 **이후**에 적용해, 실측 귀 응답에서 `125–400 Hz`·`250–1k Hz`·`1.6–3.5k Hz` 전 대역 크로스토크 캔슬 깊이와 방 진단 정확도를 높였습니다.
  - `.xtch`에 `XTCM` 트레일러(마스크 + L/R 해시)를 기록하고 다중일 이력(`room-history.bin` `XTRH v3`) 및 `빠른 정면` 이어받기에서 마이크 보정 출처가 다른 측정을 엄격히 분리해 이중 보정 및 6시간 뒤 미보정 혼합을 원천 차단했습니다.
- **실측 룸 커브 v2 (`방 진단 → 룸 커브`) & 3D 룸보정 DSP 제거 (`Source/XtcDesign.h`, `Source/RoomEqEngine.h`, `Source/PluginProcessor.*`, `Source/PluginEditor.*`, `tools/xtc_tracker.cpp`):**
  - `방 진단` 탭은 `반사 ETC`와 순수 읽기 전용 **`룸 커브`**(`25–534 Hz`, `450 ms` 가변 창 FDW · 4경로 인코히어런트 정규화 · 경험적 베이즈 수축 · 3D 머리 이동 연동)로 정리하고, 3D 룸보정 오디오 DSP와 하단/메뉴/트레이 제어 UI를 제거해 오디오 경로를 100% 순수 LTI XTC로 유지했습니다.
  - 기존 무보정 `.xtch`에 마이크 보정을 불러왔을 때 정면과 오프센터 3D 룸 커브·`RoomXRay`가 동일한 LTI 델타로 함께 갱신되도록 동기화했습니다.
- **전 화면 음수 크로스토크 캔슬(dB) 통일 & `[효과 확인]` 실측 우선 표시 (`Source/PluginProcessor.*`, `Source/PluginEditor.cpp`, `Source/MeasurePanel.cpp`):**
  - 메인 `분리도` 상단 3대역(`125–400 / 400–1.6k / 1.6–3.5k Hz`), 실시간 음장 HUD, `[귀 측정]` 예측, `[효과 확인]` 실측 수치를 모두 반대쪽 귀 잔류음 음수 dB(`−19.4 dB`, 낮을수록 또렷)로 통일하고, 정상 착석 상태에서 완료한 `[효과 확인]` 실측치를 메인 화면에 바로 반영(직접음 `0–6 ms` 및 핵심 `250–1k Hz` 함께 표시)합니다.
- **39·40차 정밀 검수 전수 반영 (`Source/Measure.h`, `Source/HeadTrackBridge.h`, `Source/DynamicConvolver.h`, `Source/ContentPhaseGuard.h`, `Source/ClosedLoop.h`, `Source/PluginProcessor.*`, `Source/PluginEditor.cpp`):**
  - **광학↔기하 양의 피드백 나선 원천 차단 (`40-1`):** `Desk`/`LeanFwd` 핀홀 배율비 $1 - w_0/w_k$에서 무스케일 물리 거리 $Z_0 = \Delta Z / (1 - w_0/w_k)$를 직접 풀어 반복 측정 시 시야각·스피커 각도·카메라 거리가 표류하던 피드백 고리를 끊고, 양귀 대칭 ITD 확장 게이트(`> +8 µs`), Step 1b `zScale` 클램프(`[0.75, 1.10]`), 오염 설정 자가 치유를 적용했습니다.
  - **Woodworth 크리핑파 회전 편향 제거 (`39-1`), 일시정지 `대기 중` HUD 복원 (`39-3`), 3D `PoseAnchorPoint::yCm` 및 `seatOff` 분리 (`39-4`), `DynamicHighPhaseConvolver` 페이드아웃 도플러 차단 및 `64`샘플 동기 지연 전환 (`39-5`), `ContentPhaseGuard` OFF 상태 리셋 및 2차 폐루프 양채널 SNR 검증 (`39-6`), `XTCE v1→v2` 일원화 업그레이드 (`40-3`), `GFC3 v8` 캐시 즉시 갱신 및 2차 보정 문구 정정 (`40-5`)** 을 모두 반영했습니다.

## 2026-12-29 주요 업데이트 (`v1.14.0` · 동적 고역 위상 잠금 · 2대역 Sub-First 리미터 · 음속 `α` 온도 보정)
- **무지연 동적 고역(`1.3–5.2 kHz`) 위상 잠금 (`Source/XtcDesign.h`, `Source/DynamicConvolver.h`, `Source/PluginProcessor.*`):**
  - `SpeakerWavefrontTracker`는 중앙 보컬 콤필터를 막기 위해 `1.1 kHz` 이하만 스피커 지연을 보정하므로, 기존에는 머리가 옆으로 `3–16 cm` 움직일 때 `1.3–5.2 kHz` 사이드 위상이 고정되어 고역 XTC 분리도가 떨어졌습니다.
  - `v1.14.0`에서는 `DynamicSideConvolver`와 병렬로 동작하는 **`DynamicHighPhaseConvolver`**를 추가해, `±360 µs` 구간을 `12 µs` 간격 `61`개 슬롯의 스무스-POCS 상대 올패스 델타(`H_delta(Δτ) = H_base·(H_rel(Δτ) − 1)`, `cCap = 0.36 < √2−1` 특이점 원천 차단)로 실시간 추적합니다.
  - 실측 인이어 응답 검증 결과: **`0.000 ms` 추가 지연(`456샘플` 유지)** · **센터(`L = R`) `0.000000 dB` 불변** · **정면(`Δτ = 0`) 비트 동일** · **`1/3`옥타브 음색 편차 `0.035 dB`(무착색)** · **`< 900 Hz` 누설 `−45.4 dB`**를 유지하면서 오프센터(`±3~16 cm`) 고역 분리도를 **`+1.66 dB` (`6 ms` 직접음) / `+0.86 dB` (`60 ms` 실방)**, LOO 미학습 측정에서도 **`+1.34 dB` / `+0.39 dB`** 끌어올렸습니다(`16 ms` 클릭리스 크로스페이드 + `±4 µs` 히스테리시스).
- **무지연 2대역 `Sub-First` 트루피크 리미터 (`Source/Limiter.h`, `Source/XtcDesign.h`, `Source/DynamicConvolver.h`, `Source/PluginProcessor.*`):**
  - `XTC`가 추가한 저역 사이드(`hdBass`)를 영위상 로그-코사인 크로스오버(`64–144 Hz`, 기하중심 `96 Hz`)로 **`< 96 Hz` 무지향 서브(`subConvolver`)**와 **`96–350 Hz` 지향성 저역(`bassConvolver`)**으로 분리(`processTriple` 입력 FFT 1회 공유)하고, 천장(`−0.30 dBTP`) 초과 시 방향감이 약한 서브부터 먼저 양보하도록 2단계 `LookaheadLimiter::process(sub, upper)`를 도입했습니다.
  - 실측 필터 기준 큰 음량 재생 시 **`165 Hz` 지향성 저역 XTC 분리도를 `+2.65 dB` 더 보존**하고 중앙 보컬 펌핑도 추가로 낮추면서, 천장 미만에서는 `0.000000 dB` 비트 투명(`isUnityIdle`)과 `0.000 ms` 추가 지연을 유지합니다.
- **음속(`α`) 실내 온도 드리프트 자동 보정 (`Source/Measure.h`):**
  - 계절·냉난방으로 실내 온도가 변하면 음속(`c ∝ √T`, `~+0.173 %/°C`)이 달라져 다중일 `150 ms` 방 반사 위상이 미세하게 늘어나거나 줄어듭니다.
  - `matchSetups`, `attachRoomHistoryToMeasuredSet`, `adoptMeasurement`, `compareFrontFilters`에 엄격한 게이트(`|α − 1| ≥ 0.0015` 및 유사도 `+0.0020` 이상 개선 시에만 적용)를 둔 1D 음속 시간축/주파수축 워핑(`α ∈ [0.985, 1.015]`, Catmull-Rom 3차 보간)을 통합해, 동일 온도 측정은 `100%` 비트 동일하게 유지하면서 **실제 다중일 측정(`+2.2°C`, `α = 1.004`)에서 `250–1250 Hz` `+0.52 dB`**, **계절 `±4–7°C` 변화에서 `+5.16 ~ +7.16 dB`**의 분리도를 복원합니다.
- **기본 `분리도` 화면에 실시간 음장 HUD 통합 (`Source/PluginEditor.h/.cpp`):**
  - 상단 `저음 · 중음 · 중고음` 분리도 수치와 중복되던 정적 분리도 곡선 그래프를 없애고, 그 넓은 영역에 기존 우측 `음장` 탭의 **±90° 실시간 음장 아크 레이더(좌)**와 **실시간 대역 분리도 막대 · 음장 폭/위상 상관/실효 분리 KPI(우)**를 2열 레이아웃으로 옮겨 통합했습니다.
  - 우측 패널은 **`[위치 | 카메라]`** 2탭으로 단순화되어, 음악을 들으면서 왼쪽의 실시간 음장 HUD와 오른쪽의 3D 헤드트래킹 레이더를 탭 전환 없이 동시에 볼 수 있습니다.
- **38차 검수 안정성 보강 (`38-1 · 38-4 · 38-5`) & 전 기능 정량 감사 고도화:**
  - 세션 간(`Editor.exe` ↔ `AUDIODG.EXE`) `%ProgramData%\LucidField` 캐시·플래그의 교차 세션 NTFS DACL 및 `icacls` 권한 치유와 `eqApoGuiHost` 곡선 캐시 즉시 갱신을 통합하고, `DynamicHighPhaseConvolver`를 `384 kHz` `10240`탭(`kMaxParts=160`)·무대기 3-뱅크·`1.3–1.6 kHz` 잔여 위상 `(1 − lowAlignShare(f))·Δτ` 정합으로 보강했으며, `Editor.exe` 64k 분석 스레드에서는 2-컨볼버 고속 경로(`0.82% CPU`)를 사용하도록 최적화했습니다.
  - **DSP·XTC 엔진 실측 고도화:** `DynamicHighPhaseConvolver` 범위를 `±360 µs (61슬롯) → ±600 µs (101슬롯)` 연속 인접 슬롯 선형 보간 + `> 600 µs` 부드러운 코사인 감쇠 + 64샘플 클릭리스 뱅크 스왑 + `DynamicSideConvolver` 입력 FFT 공유(`stepSharedBlock64`)로 확장하고 내부 POCS를 `24 kHz` 서브밴드로 최적화해 빌드 시간을 유지하면서 `x = 12–16 cm` 고역 분리도를 `+2.42~+2.55 dB` 높였습니다. `LookaheadLimiter`에 `O(1)` 모노토닉 덱·지연 `evalTp3`·서브베이스 `16 ms` 홀드+`rearmTol`을 적용해 `35/45 Hz` 대전력 서브베이스 THD를 `1.044% → 0.056%`(`subShare` 단독 `0.000%`)·`384 kHz` CPU를 `2.84×` 낮췄고, `ContentPhaseGuard`는 `double` 이득 평활 + 초음파 데시메이션 + `kCtrlStride = 8`로 `48/192 kHz` 무음 정체 해소 및 CPU `2.3–6.2×` 절감을 달성했습니다. `RoomEqEngine`의 192/384 kHz `170.7 ms` 룸모드 해상도(`32768/65536`탭), 라이브 `초정밀 저역(8 ↔ 12 ms)` 동기 크로스페이드 스왑, 플래그 파일 직렬화 락도 함께 보강했습니다.
  - **실시간 음장 HUD · UI · 트레이 고도화:** `LiveStageMeter` 중첩/점음원 분해로 하드팬 유령 로브(`34.0% → 0.0%`) 제거 및 바이패스 자연 감쇠, `분리도` HUD의 3D 자세 앵커 연동 대역 분리도·`0–30 dB` 막대·실시간 상태(`리미터`/`역위상 보호`/`3D 룸보정`)·원래 대비 지금(`원래 → 지금`) 직관적 툴팁, 비동기 카메라 열거, 트레이 `3D 룸보정` 서브메뉴(`끔`/`전체 저역`/`ART 공존`)와 측정·업데이트 툴팁을 추가했습니다.
  - **헤드트래킹·측정·열 드리프트·방 진단 정밀화:** 2원 정확 삼변측량(`Shift-R 18 cm` 깊이 오차 `-0.78 → 0.00 cm`) 및 닫힌형 스피커 거리 삼각측량(`-2.80% → 0.000%`), `warpSpectrumFreqScale` 4배 제로패딩 + Catmull-Rom 3차 보간(열 드리프트 스캘로핑 `1.47 → 0.00 dB`, `-16.5 dB` 노치 `0.040 dB`), 좌/우 스피커 동측 피크 기준 ITD 보존 열 워핑 및 `compareFrontFilters` 정직한 전/후 비교, `ClosedLoop` 2차 고조파 회피 잡음 창(`-145..-55 ms`)·`350 ppm`/`1.2 ms`/`18 dB` 게이트, `OneEuroFilter` 감속 속도 스무딩, `HeadFit` 하안면 가림 사전분산 정규화, `EarAim::zeroFor` 배럴 왜곡 3변수 역변환(`0.0000 cm` 허위 깊이), `RoomXRay` 스펙트럼 잡음 추정 및 기하 정렬 What-If 마스크를 반영했습니다.

## 2026-12-29 주요 업데이트 (`v1.13.2` · 전 영역 정밀 감사 수정 & DSP·헤드트래킹·업데이터 강화)
- **실시간 DSP·오디오 안전성·성능 강화 (`Source/Limiter.h`, `Source/DynamicConvolver.h`, `Source/RoomEqEngine.h`, `Source/ContentPhaseGuard.h`, `Source/EngineBridge.h`, `Source/XtcDesign.h`):**
  - **리미터 아이들 복귀 복구 & 고샘플레이트/NaN 방어:** `Limiter::GainWindow`의 IEEE-754 고정소수점 드리프트 정체를 수정해 무음 구간 `engineSleeping` 0% CPU 전환을 복구했고, `ContentPhaseGuard` 30 Hz HPF를 `double` 정밀도로 승격해 192/384 kHz 극점 드리프트를 제거했습니다. `DynamicSideConvolver`의 Stage-2 최대 파티션을 `64 → 128`로 확장해 352.8/384 kHz 65536탭 절단을 해소했고, `SpeakerWavefrontTracker`에 `NaN` 방어 클램프와 샘플레이트 불변 슬루 레이트를 적용했습니다.
  - **x64 SSE2 복소 MAC 벡터화 & 131072-pt FFT 테이블:** `DynamicSideConvolver`와 `DynamicRoomConvolver` Stage-1/Stage-2 주파수 영역 누적에 기준선 x64 SSE2 4-레인 복소 MAC을 도입하고, `fftTwiddlesFwd64k`를 `131072`까지 확장해 44.1 kHz 리샘플링과 오디오 스레드 컨볼루션 부하를 줄였습니다.
  - **오프센터 `XTCR` 이중 적용(`ΔC²`) 수정 & 3-뱅크 락프리 스왑 강화:** `XtcDesign` 오프센터 포즈(`XTPM`·구형 5자세·합성 Z)에서 2차 폐루프 잔차(`XTCR`)가 두 번 곱해지던 버그를 수정했고, `DynamicSideConvolver`에 `writerMutex` + 슬롯 가드 + `pos2 == kB2` 동기 뱅크 전환과 `RoomEqEngine` 슬립-웨이크 무음 잔류 0화를 적용했습니다. `EngineBridge` 텔레메트리 시퀀스 락도 원자적 CAS 비차단 게시와 16 ms 스로틀로 경합을 제거했습니다.
- **헤드트래킹·광학·프로필·측정 정밀도 및 동시성 강화 (`Source/HeadTrackBridge.h`, `tools/HeadFit.h`, `tools/xtc_tracker.cpp`, `Source/EarProfiles.h`, `Source/EarAim.h`, `Source/PluginProcessor.*`, `Source/Measure.h`, `Source/ClosedLoop.h`, `Source/RoomXRay.h`):**
  - **데드락·크로스스레드 레이스·크로스프로세스 경합 제거:** `prepareToPlay`/`saveGuiCurvesCache` AB-BA 락 역전, 백그라운드 `run()` 스레드의 오디오 상태 직접 변이, `HeadTrackSharedMap::writeControl` 크로스프로세스 RMW 유실, `EarProfiles` 멀티프로세스 레이스를 모두 해소했습니다. `HeadTrackBridge` 프리뷰 리스 갱신은 락프리 원자 교환으로 전환했습니다.
  - **광학/트래킹 일관성 및 반응성 강화:** `OneEuroFilter` 2프레임 이동 감지와 예측 리드 게이트 분리, `lumaUnstable`의 횡/요(`xyRel`)·깊이(`zRel`) 분리, `HeadFit` `PictureFit` 단위 가림/상안면 비율 보존, `RoomKeeper` 회전 룸 좌표(`prec.reserved[0]`)의 `AUDIODG`·패널·트레이·가이드 측정 전 구간 동기화, `calibratedDistanceCm()` 및 `EarAim` 배럴 왜곡 역변환 정합, `heldYCm` 프레임 기준 미분 정밀화를 적용했습니다.
  - **측정·폐루프·방 진단 보강:** `Measure::applyClosedLoopToCachedSpectrum`의 정확한 2×2 Mid-Side 캐스케이드 복원, `ClosedLoop` HDMI/eARC keep-alive 및 `analyzeLiveVerify` L/R 스왑 피크 창 수정, `MeasureAudio` MMCSS/QPC 갭 보정/스톨 워치독 통일, `RoomXRay` 96/192 kHz FFT 확장 및 What-If 반사체 상호배타 게이트를 적용했습니다.
- **UI·업데이터·패키징 하드닝 (`Source/PluginEditor.*`, `Source/AppUpdater.h`, `CMakeLists.txt`, `tools/LucidFieldTracker.rc.in`, `deploy_eqapo.ps1`, `install*.ps1`, `.github/workflows/build.yml`):**
  - `WinHTTP` 수동 5홉 리다이렉트 호스트 검증, `reconcileUpdateState` 자동 정리, 비차단 백그라운드 업데이터 워커(창 닫기 시 0 ms), 트래커 정상 종료 신호(`LucidField-tracker-stop.flag`), `LucidFieldTracker.exe` `VERSIONINFO` 리소스 내장, 필터 탭 `한도` 점선 실제 DSP(`+6/−9 dB`, `100–300 Hz ±12 dB`, `1.0–1.56 kHz` 테이퍼) 동기화, 설치 스크립트 원자적 교체·중첩 복사 방지·백업 3개 자동 정리 및 CI 태그-버전 일치 게이트를 추가했습니다.

## 2026-12-29 주요 업데이트 (`v1.13.1` · 37차 정밀 검수 5건 전수 수정 & 정확도 최우선 3단계 헤드트래킹 고도화)
- **37차 검수 5건 전수 수정 (`37-1`~`37-5`):**
  - **`37-1` 비가관측 `RoomKeeper` 초점거리 오염 차단 & 자가 치유:** 무회전 상태에서 `RoomKeeper` 초점거리 역주입으로 `Elgato Facecam MK.2`(`177.5 cm`)가 `239.95 cm`로 팽창하던 문제를 원천 차단하고, 음속 실측 출처(`lens_acoustic=1`) 게이트와 부팅 즉시 자가 치유 + `RoomAnchor` `≥ 8°` 회전 가드를 적용했습니다.
  - **`37-2` `Measure.h` 렌즈 보정 선행 & 무왜곡 1:1 `XTPM` 앵커 + 히스토리 로더 복구:** 렌즈 `HFOV`/`k1` 보정을 3단계 `XTPM` 스탬핑 앞으로 옮기고 `1.498f` 하드코딩을 제거해 첫 광각·협각·배럴 측정에서도 `.xtch` 앵커와 런타임 트래커가 1:1 일치하도록 바로잡았으며 `loadMeasurePoseHistory`의 `face_depth_scale`/`lens_tan_hfov2`/`lens_k1` 파싱을 복구했습니다.
  - **`37-3` 데몬·프로필·좌석 영점·가이드 측정·`SearchingFace` 렌즈 완전 동기화:** `saveDaemonConfig` 덮어쓰기 소실, `EarProfiles`/`SeatZero`/`MeasurePanel`의 기본 `1.498` 폴백, 얼굴 미검출 중 `prec.lensTanHalfHfov2 = 0` 드롭을 모두 해소했습니다.
  - **`37-4` 배럴 왜곡 단조 구간 클램프 & `HeadFit` 기각 스텝 야코비안 복원:** 광각 배럴 가장자리 폴딩 특이점(`ru ≤ 0.92 / √(-3|k1|)`)과 `HeadFit::refine()` 기각 스텝 시 `read3[]`/`lowerOccluded` 오염 및 `solve()` 중앙값 가드를 보강했습니다.
  - **`37-5` 관리자 업데이터 비승격 트래커 실행 플래그 수정:** `AppUpdater::spawnTrackerProcess()`에 `SeImpersonatePrivilege` 활성화와 `CreateProcessWithTokenW` 불법 `DETACHED_PROCESS` 제거(`CREATE_NO_WINDOW` 단독)를 적용했습니다.
- **1단계 — 개인 3D 얼굴 깊이(`faceDepthScale`) 자동 보정 · 안경 반사 마스킹 · 하안면 가림 락 유지 (`tools/HeadFit.h`, `Source/HeadTrackBridge.h`, `Source/Measure.h`, `Source/EarProfiles.h`):**
  - 8자세 인이어 측정의 `고개 좌/우 회전(Yaw-L/R)`에서 음속 ITD 실측 귀 중심과 광학 헤드 중심의 잔차를 DC 편차 제거 최소제곱으로 풀어 개인별 3D 얼굴 깊이·이어-피벗 배율(`face_depth_scale`, `0.72–1.32`)을 자동 보정·프로필별 저장합니다(`deep=0.78/1.24` 회전 시 횡누설 `-39~-41%`, 깊이 누설 `-25~-57%`).
  - `HeadFit::read()`가 블러·그라디언트 계산 **이전**에 국소 포화 반사(`luma ≥ 246` + 4이웃)를 사전 마스킹해 안경 모니터 반사 환경에서 락 성공률 `0/5 → 5/5`, 횡오차 `7.11 → 0.70 cm (-90%)`로 복원했습니다. 컵·손으로 하안면이 가려진 경우에도 순수 Cauchy IRLS 정밀도를 훼손하지 않고 상안면 유사도(`uLike`)로 락 유지 마진을 `+0.20` 끌어올렸습니다.
- **2단계 — 3-Ruler 강체 상안면 깊이 정합 · 신뢰도 가중 적응 1-Euro 필터 · 무편향 적응 높이(`heldYCm`) (`tools/HeadFit.h`, `Source/HeadTrackBridge.h`, `tools/xtc_tracker.cpp`, `Source/PluginProcessor.cpp`):**
  - `HeadFit`이 수렴된 야코비안을 재사용해 추가 영상 샘플링 없이(`< 5 µs`) 눈·눈썹 강체 상안면 스케일 비율(`upperScaleRatio`)과 하안면 가림 플래그를 64바이트 ABI 불변 `PosePrecisionBlock`으로 전송하고, `trustedDepthConcordantCm()` 3중 자(전체·상안면·검출 박스) 정합으로 말하기·턱괴기 허위 깊이는 `-96%` 차단하면서 실제 `+8/+10 cm` 앞숙임·기대기 오차를 `-39~-54%` 줄였습니다.
  - `OneEuroFilter`에 프레임 신뢰도(`lumaUnstable`, `HeadFit::like`, `lowerOccluded`, `faceCutAt`) 가중치를 통합해 정상 정지·이동은 `100%` 비트 동일하게 유지하면서 3프레임 노출 플래시·가림 글리치(`+3.8 cm`)를 `2.94 → 0.05 cm (-98%)` 억제했습니다. 오디오 스레드의 `heldYCm`도 무편향 적응 필터로 정지 수직 흔들림 `-60%`, `+10 cm` 일어남 응답 `60 → 10 ms`를 달성했습니다.
- **3단계 — 카메라 실제 시야각(`HFOV`) & 1차 방사 배럴 왜곡(`k1`) 자동 보정 (`Source/HeadTrackBridge.h`, `tools/RoomKeeper.h`, `Source/Measure.h`, `tools/xtc_tracker.cpp`):**
  - 8자세 측정(`LeanFwd/Desk`·`Shift-L/R`)의 경험적 베이즈 소프트-임계 `HFOV` 추정 및 릿지 정규화 방사 왜곡 `k1` 추정으로 음속 기준 렌즈 파라미터(`lens_acoustic=1`)를 자동 보정하고, `RoomKeeper`는 웹캠이 실제로 `≥ 8°` 이상 회전했을 때만 내부 룸 추적 초점거리를 갱신해 기본 84° 웹캠은 무회귀로 유지하면서 60° 협각 및 85–95° 광각·배럴 렌즈(`k1 = -0.14`)의 깊이·가장자리 오차를 `53–79%` 줄였습니다.

## 2026-12-29 주요 업데이트 (`v1.12.0` · 우측 3탭 대칭 개편 · 외부 DLL 0 네이티브 자동 업데이트)
- **우측 패널 `신호 모니터`·`출력 점검` 제거 & 3×3 대칭 UI 완성 (`Source/PluginEditor.h/.cpp`, `tools/xtc_tracker.cpp`):**
  - 우측 패널을 **`[위치 | 음장 | 카메라]`** 3탭으로 정리해 좌측(`[분리도 | 필터 | 방 진단]`), 측정(`[정밀 측정 | 빠른 정면 | 효과 확인]`)과 전체 UI를 3×3 대칭 구조로 통일했습니다.
  - **`역위상 보호`** 토글을 상단 프로필 메뉴 및 시스템 트레이 메뉴로 이관하고, 프로필 버튼 툴팁에 현재 엔진 요약(`자세 · 탭 · 샘플레이트 · 지연`)을 한 줄로 통합했습니다(상단 경고 배너 `engineTrouble()` 및 CLI `loopback_check`는 그대로 유지).
- **외부 DLL 없는 네이티브 자동 업데이트 (`Source/Version.h`, `Source/AppUpdater.h`, `tools/xtc_tracker.cpp`, `.github/workflows/build.yml`):**
  - Windows 내장 **`WinHTTP` (TLS + GitHub 호스트 화이트리스트) + `BCrypt` (SHA-256)** 만으로 GitHub Releases 최신 버전을 백그라운드 확인·검증·스테이징합니다(`자동 업데이트` 기본 켜짐, `AUDIODG.EXE` 오디오 스레드 네트워크/I/O `0`).
  - Equalizer APO-XT 환경에서는 새 버전 번들 폴더(`LucidField-vX.Y.Z-<stamp>.vst3`) 생성과 `config.txt` 원자적 경로 교체로 **UAC 없이, 오디오 재시작 없이 `< 50 ms` 무중단 핫스왑**하며, Equalizer APO `Editor.exe`가 열려 있을 때는 `waiting_editor_close`로 대기하다 닫히는 즉시 2초 내 자동 적용합니다. Program Files Equalizer APO 환경에서는 갑작스러운 UAC 팝업 없이 트레이·패널 클릭 시 1회 승인으로 설치합니다.

## 2026-12-29 주요 업데이트 (`v1.11.0` · 측정 파이프라인 3탭 원스톱 통합 · 리클라이너 인체공학 8자세 · USB 자동 2차 폐루프)
- **측정 UI 5탭 → 3탭 단순화 (`Source/MeasurePanel.h/.cpp`):** 기존 `[9자세]` · `[연속 스캔]` · `[빠른 정면]` · `[2차 보정]` · `[효과 확인]`을 **`[정밀 측정]` · `[빠른 정면]` · `[효과 확인]`** 3탭으로 통합했습니다. 언제든 1클릭으로 2차 잔차 보정을 되돌릴 수 있는 `[2차 보정 원복]` 버튼과 단독 녹음기 사용자를 위한 `[2차 보정음만 따로 재생]` 보조 동선을 제공하며, `[녹음 파일 열기]`는 기존 9자세·45초 연속 스캔·단독/인라인 폐루프·효과 확인 WAV를 모두 자동 식별해 하위 호환합니다.
- **리클라이너·등받이 인체공학 8자세 개편 (`Source/Measure.h`, `Source/MeasureAudio.cpp`):** 등받이에 막혀 타임아웃·중복 좌표가 나던 `9번 기대기`를 기본 측정에서 제거하고, **`1·5번 정면(z = 0 cm)` = 등받이에 편하게 기댄 주 감상 영점**, **`4번 바로 앉기(z ≈ +10 cm)` = 등받이에서 등을 떼고 허리를 세운 중간 자세**, **`8번 책상(z ≈ +25~50 cm)`** 8자세 구성과 한국어 음성 안내(`clearxtc_voice_t8_v3`)로 `[기댄 자세 ↔ 바로 앉기 ↔ 책상]` 전 구간을 타임아웃 없이 커버합니다.
- **USB 직결 원스톱 2차 폐루프 잔차 보정(`XTCR`) 자동 통합 (`Source/ClosedLoop.h`, `Source/MeasurePanel.cpp`, `Source/GuidedTake.h`):** USB 마이크 직결(`정밀 측정` / `빠른 정면`) 시 단일 `MeasuringFlagLease` 안에서 **1단계 개루프 측정 → ~0.25초 인메모리 1차 분석·`C0` 합성(`roomInvariantMix = 0.0` 고정, `빠른 정면`은 기존 오프센터 `XTPM`/`XTCE`·거리 사전 승계) → 웹캠 정면 영점 복귀 락(`±3.0 cm, ±5.5 cm, ±5.0°`, 0.65초 정지) → `14.9초` 고속 폐루프(`ClosedLoopSpec::makeInlineUsb()`, `2.20 s` 풀밴드 스윕)**를 연속 수행합니다. 교차검증 통과 시 가역 `XTCR`을 단일 `.xtch`에 자동 결합하며, 1차 필터가 이미 최적이거나 잡음이 섞인 경우에도 1차 결과를 100% 안전하게 보존합니다.
- **스피커 각도·거리 3D 이어-피벗 요(Yaw) 보정 & 정중선 거리 게이트 (`Source/Measure.h`):** 좌우 고개 회전 시 귀 회전 지렛대(`+2·r_h·sin(yaw)·cos(θ)`)와 대구경 두상(`±16°` 게이트), 정중선 대칭 거리 삼각측량(`|dx| ≤ 5.5 cm`)을 반영해 실측 각도·거리 추정 정밀도를 끌어올렸습니다.

## 2026-12-29 주요 업데이트 (`v1.10.4` · 방 진단 ISO 3382 정밀화 · 룸보정 8192탭/SBIR 딥 보호 · 카본 35차 검수 6건 완전 반영)
- **룸보정 정밀 추출 & `8192`탭(`170.7 ms`) 무지연 최소위상 FIR (`Source/XtcDesign.h`, `Source/RoomEqEngine.h`):**
  - `32768`-FFT(`1.465 Hz/bin`) + **주파수 적응형 로그-가우시안 스무딩**(`≤ 110 Hz` `1/12`옥타브 → `≥ 220 Hz` `1/6`옥타브) + **3회 반복 로버스트 로컬 선형 타겟(`≥ 22 Hz`)**을 도입해 `+9 dB` Dirac ART 경사 커브의 `25 Hz` 경계 오차를 `0.04 dB` 수준으로 없애고, 강한 룸모드·소거 딥이 타겟 기준선을 끌어당겨 주변 대역이 과보정되던 현상을 제거했습니다.
  - **Q-감지 비최소위상(SBIR) 소거 딥 보호:** 완만한 최소위상 딥은 부드럽게 복원하되 벽·책상 간섭으로 생긴 날카로운 소거 노치(`−10 dB` 등)에 과도한 부스트를 쏟아 헤드룸 낭비와 잔향 울림을 유발하지 않도록 자동 완화합니다.
  - **최소위상 FIR `4096 → 8192`탭(`170.7 ms`, `D = 0` 무지연 유지):** `38 Hz` 급경사 룸모드 컷 오차를 `2.44 dB → 0.16 dB`로 대폭 줄이면서 `> 600 Hz` `0.000 dB` 무간섭과 `9.50 ms` 시스템 지연을 그대로 유지합니다.
- **카본 35차 정밀 검수 6건 전수 수정 (`35-1`~`35-6`, `Source/PluginProcessor.*`, `Source/RoomEqEngine.h`, `Source/Measure.h`, `Source/MeasurePanel.cpp`):**
  - **`35-1` 리미터 `bassFirst` 위상·진폭 정합:** `roomEqConvolver`를 `processChain` 입력단으로 이동해 XTC 분리도(`0.000 dB` 불변)를 유지하면서 `addL/addR`이 동일한 룸 EQ 위상·이득으로 `LookaheadLimiter`에 전달되어 천장 돌파 오버슈트를 원천 차단하고, 직렬 슬립 드레인(`xtcTailTaps + roomTailTaps`)을 보정했습니다.
  - **`35-2` `GFC3 v6` 정면 룸보정 캐시:** `roomeq != Off` 활성 상태에서도 Equalizer APO `Editor.exe`가 `.xtch` 풀 로드나 `8192`탭 `redesign()` 없이 즉시 고속 경로를 유지하며 프리뷰 그래프에 룸보정을 반영합니다.
  - **`35-3` 오프센터 파면 정렬 추출:** `tracking7` 및 `45초 연속 스캔`의 오프센터 룸 맵 추출 시 `delayLowIR` 파면 정렬과 양 스피커 `min/max(pk0, pk3)` 창 보호를 적용해 `x = ±22 cm` 이동 시 생기던 허위 콤필터 왜곡을 `> 10×` 억제(`~0.1 dB`)했습니다.
  - **`35-4` `DynamicRoomConvolver` 3-뱅크 락프리 & `pos2 == 512` 동기 스왑:** 뱅크별 독립 `targetWeights`를 가진 `banks[3]` 구조와 Stage-1(`64`)/Stage-2(`512`) 동시 전환으로 데이터 레이스와 모드 전환 시 `9.33 ms` 하이브리드 오버슈트를 차단했습니다.
  - **`35-5` Dirac/저역 토글 시 다중일 이력 보존:** 물리 스피커 배치가 바뀐 경우(`physSetupChanged`)에만 `room-history.bin`을 초기화하고, 일시적 Dirac ON/OFF 토글(`bassChanged`)에서는 누적 다중일 이력을 보존합니다.
  - **`35-6` 스피커 각도·거리 자동 추정 정밀화:** 9자세 `estimateSpeakerGeometry`에 `opticalScale` 반영·`LeanFwd(≥ 8 cm)` 제곱 가중 삼각측량·`outGotDist` 분리(미추정 시 `200 cm` 덮어쓰기 금지)를 적용하고, 45초 연속 스캔에도 순수 음향 전방 프레임(`dz ≥ 12 cm`) 거리 삼각측량과 10프레임 미만 소수 스캔의 반각 널뛰기 차단을 추가했습니다.
- **방 진단 ISO 3382 Lundeby `T15` · 서브빈 룸모드 · 기하 반영 반사 분석 (`Source/RoomXRay.h`, `Source/PluginEditor.cpp`):**
  - `150 ms` 창 절단으로 인해 `RT60 > 350 ms` 거실 잔향이 실제보다 짧게 왜곡되던 슈뢰더 적분에 **Lundeby 꼬리 에너지 보정 + ISO 3382 최소제곱 회귀**를 적용해 잔향 시간 정확도와 스윕 간 일관성을 대폭 개선했습니다.
  - 룸모드 검출을 `32768`-FFT 코히런트 모노+스테레오(`0.72/0.28`) · 로버스트 로컬 선형 타겟 · **포물선 서브빈 주파수 보간(`< 0.15 Hz`)**으로 통일해 `+9 dB` 하우스 커브에서 허위 `30 Hz` 모드가 뜨지 않게 하고, 초기 반사 지연의 서브샘플 정밀화·반대귀 교차반사 창(`±0.55 ms`)·스피커 거리 기반 반사체 분류 및 중저역/중고역 분리 DRR 툴팁을 추가했습니다.

## 2026-12-28 주요 업데이트 (`v1.10.3` · 다중 인스턴스 스피커 배치 덮어쓰기 근본 수정 & Windows 공유 잠금 내성 I/O)
- **다중 인스턴스 `checkMyEarsFile()` 구(舊) 메모리 값 덮어쓰기 근본 수정 (`Source/PluginProcessor.cpp`):** Equalizer APO 편집기·DAW 등에서 플러그인 인스턴스 2개 이상이 같은 신호 폴더를 공유할 때, 수동 보조 인스턴스의 백그라운드 감시가 디스크 최신 설정 대신 자신의 구(舊) 캐시 각도/거리로 `LucidField-headtrack.cfg`를 덮어써 프로필 전환 직후 스피커 배치가 되돌아가던(`dip=0`/`def=0`) 경쟁 조건을 근본 제거했습니다(항상 디스크 최신 설정 기준 판정 + 구형 파일 수동 플래그 정리는 초기 로드·명시적 전환 시에만 기록).
- **`FILE_SHARE_DELETE` 허용 읽기 & 백신 잠금 폴백 쓰기 (`Source/HeadTrackBridge.h`, `Source/EarProfiles.h`):** Windows Defender 실시간 검사나 MSVC 기본 `std::ifstream`(`FILE_SHARE_DELETE` 미포함)이 설정·프로필 파일을 점유한 순간에도 `MoveFileExW` 충돌로 설정 저장이 누락되지 않도록 `readTextFileResilient`/`writeBytesResilient`/`copyFileAtomic`(동일 내용 중복 쓰기 생략 + 공유 덮어쓰기 폴백)을 도입하고 `setSpeakerGeometry`를 `myEarsCheckLock`까지 직렬화했습니다.

## 2026-12-28 주요 업데이트 (`v1.10.2` · 실측 하우스 커브(`Dirac ART` 등) 보존 표시 & `25 Hz` 경계 스무딩 정밀화)
- **로그 주파수(`1/k`) 가중 `≥ 22 Hz` 옥타브 스무딩 (`Source/XtcDesign.h`):** 기존 `extractRoomEqPoseMap()`의 1옥타브 스무딩이 `20 Hz` 미만 스윕 롤오프 구간까지 평균하고 선형 FFT 빈 가중치를 사용해 `+9 dB` Dirac ART 등 우하향 하우스 커브의 `25–32 Hz`에 허위 `+3 dB` 경계 피크가 생기던 현상을 제거했습니다(`minK = ceil(22 Hz / binHz)` + `1/k` 로그 대칭 가중치 적용 → `25 Hz` 허위 편차 `+3.05 → +0.53 dB`).
- **실측 방 응답(하우스 커브 포함) · 보존 타겟 곡선 표시 (`Source/RoomEqEngine.h`, `Source/PluginProcessor.*`, `Source/PluginEditor.*`):** `[룸보정 곡선]`이 편차(`0 dB` 기준)만 표시해 Dirac ART `+9 dB` 저역 상승이 평평해 보이던 UX를 개선해, **`타겟(보존 하우스 커브 점선) · 측정(실측 응답) · 필터(0 dB 기준 파란선) · 보정 후(타겟 추종 실선)`** 4개 곡선과 자동 비대칭 Y축(`−6 ~ +18 dB` 등 `6 dB` 격자)으로 하우스 커브 보존 상태와 룸모드 교정 폭을 직관적으로 확인할 수 있게 했습니다.
- **Windows NTFS 고속 프로필 전환 & 룸보정 동시 전환 레이스 근본 수정 (`Source/HeadTrackBridge.h`, `Source/EarProfiles.h`, `Source/PluginProcessor.*`):** `savePersistedConfig` 동일 밀리초 `.tmp` 충돌, `loadPersistedConfig`의 `ec != 0` 조기 중단 및 미로드 시 기본값(`25.9°`) 덮어쓰기, `EarProfiles` `MoveFileExW` 재시도 누락, `duplicate/register/setSpeakerGeometry` 락 직렬화, 그리고 `reloadRoomEqBankLocked` 도중 `끔` 전환 경쟁 조건을 모두 수정해 GitHub Actions 태그 빌드 간헐 실패(`dip=0`)를 근본 차단했습니다.

## 2026-12-28 주요 업데이트 (`v1.10.1` · 실시간 3D 룸보정 곡선 시각화 `25–600 Hz`)
- **`[방 진단]` 탭 `[반사 ETC]` / `[룸보정 곡선]` 전환 그래프 (`Source/RoomEqEngine.h`, `Source/PluginEditor.*`):**
  - `전체 저역` 또는 `ART 공존` 선택 시 `25–600 Hz` 전용 로그 그래프가 자동으로 열려 **측정된 방 응답(보정 전 점선) · 실시간 적용 필터(파란색 + 음영) · 보정 후 예상 응답(진한 실선)** 3개 곡선을 한눈에 비교할 수 있습니다.
  - `ART 공존` 선택 시 `< 150 Hz` Dirac ART 보호 구간 음영과 `150 Hz` 경계선을 함께 표시하고, 마우스 호버로 임의 주파수의 `측정 / 필터 / 보정 후 (dB)` 값을 바로 읽을 수 있으며, 헤드트래킹 중 머리 위치(`x, y, z`)가 바뀌면 곡선과 `최대 컷 · 35–150 / 150–400 Hz 기복 변화` 수치가 실시간으로 따라 움직입니다.

## 2026-12-28 주요 업데이트 (`v1.10.0` · 무지연 3D 헤드트래킹 동적 룸보정 엔진)
- **무지연(`0.000 ms`) 공통모드 최소위상 3D 동적 룸보정 (`Source/RoomEqEngine.h`, `Source/PluginProcessor.*`, `Source/PluginEditor.*`):**
  - 기존 인이어 측정 시 추출된 `XTCE` 3D 공간 음향 지도(`54`빈 `1/12`옥타브, `25–534 Hz`)로부터 실시간 켑스트럼 힐베르트 변환으로 인과 최소위상 FIR(`4096 × scale`탭, `D = 0`샘플, 프리링잉 `< −110 dB`)을 합성하고, 좌우 스피커에 동일한 스칼라 필터(`W_L == W_R`)를 적용해 **추가 지연 `0.000 ms`(`9.50 ms` 유지)** · **XTC 분리도 손실 `0.000 dB`** · **중고역(`> 600 Hz`) `0.000 dB` 무간섭(마이크 이개 특성 보호)**을 수학적·실측으로 보장합니다.
  - **2가지 선택형 옵트인 모드 (기본 `끔`, `LucidField-roomeq.flag` 저장 · `APVTS = 1` 유지):**
    - **`전체 저역 (32–380 Hz)`:** 일반 거실·Dirac OFF 환경의 저역 룸모드(`41 Hz` 등)와 책상·앞숙임 이동 편차를 통합 보정합니다(피크 컷 최대 `−10 dB`, 딥 보강 최대 `+3.5 dB` 소프트클립, 잔향 감쇠 가속).
    - **`ART 공존 (150–420 Hz)`:** `150 Hz` 미만은 Dirac ART에 그대로 맡기고(`25–105 Hz` 변동 `< 0.01 dB`), ART 위쪽 룸모드(`~164 Hz`)와 책상·앞숙임 경계면 증폭만 3D 추적 보정합니다.
  - **3D 위치 전용 크리깅(`x, y, z`, 고개 회전 `yaw` 불변):** 방 정재파의 물리 특성에 맞춰 3D 좌표만 보간(`{22, 16, 20} cm`, 연속 Top-8 워터필링, 정면 `3.5–6.5 cm` 스위트스팟 데드밴드)하며, 스테레오 가드너 오버랩-세이브 컨볼버(`0.22–0.47%` CPU, 스택 `< 1 KB`)로 3D 이동 및 모드 전환 시 클릭 없이 `20 ms` 크로스페이드합니다.
  - **UI & 안정화:** 프로필 메뉴 및 `[방 진단]` 탭 하단에 `끔 · 전체 저역 · ART 공존` 원클릭 전환 바와 실시간 상태 표시를 추가했습니다. 또한 Windows 원자적 설정 교체 시 `loadPersistedConfig` 재시도와 `switchEarProfile`/`setRoomEqMode` 직렬화 락을 보강해 고속 연속 프로필 전환 및 플래그 감시 경쟁 조건을 원천 차단했습니다.

## 2026-12-28 주요 업데이트 (`v1.9.4` · 3D 룸보정 기반 `XTCE` 지도 · 저역 상태 감지 · 적응형 깊이 융합)
- **`XTCE` v1 3D 공간 음향 지도 트레일러 & 저역/Dirac 상태 변화 감지기 (`Source/XtcDesign.h`, `Source/Measure.h`):** `9자세` 및 `45초 연속 스캔` 측정 시 `25–534 Hz` 54빈 3D 방 편차 지도를 저장(구형 `XTCL` 자동 정면 폴백)하고, `matchSetups`에 `32–180 Hz` 저역 상태 변화 감지(`kBassStateChangeDb = 2.2 dB`)를 추가해 Dirac ON/OFF 전환 시 다중일 이력 오염을 방지했습니다.
- **적응형 음속 기준 광학 `z` 클램프 & `RoomXRay v2.1` (`Source/Measure.h`, `Source/RoomXRay.h`):** 정면·고개회전·기대기 구간은 음향 기준 `±1.8 cm`, 깊은 책상 구간은 `±5.5 cm`로 적응 클램프해 고개 회전 시 `+6 cm` 깊이 팽창을 제거하면서도 기대기·책상 1:1 스케일을 유지했습니다.

## 2026-12-28 주요 업데이트 (`v1.9.3` · 프로필 전환·스피커 배치 동기화 레이스 근본 수정)
- **프로필 전환(`switchEarProfile`) ↔ 백그라운드 파일 감시(`checkMyEarsFile`) 원자화 (`Source/PluginProcessor.cpp`):**
  - 기존 `switchEarProfile`이 `applyProfileHeadTrackState`보다 먼저 `bumpEarsStamp()`를 호출해 백그라운드 스레드의 `checkMyEarsFile()`이 전환 직전의 옛 스피커 각도·거리로 새 프로필의 `headtrack.cfg`를 덮어쓸 수 있던 멀티스레드 레이스 조건(`v1.9.0`·`v1.9.1` GitHub Actions 태그 빌드 간헐 실패 원인)을 근본 수정했습니다.
  - `switchEarProfile` 전체를 `myEarsCheckLock`으로 직렬화해 `activateProfile → applyProfileHeadTrackState → checkMyEarsFile(true) → bumpEarsStamp` 순으로 원자 처리하고, `checkMyEarsFile`의 자동 배치 동기화도 `htCtrlLock` 내부에서 read-modify-write 하도록 보강했습니다(10회 연속 프로필 전환 레이스 스트레스 테스트 추가).

## 2026-12-28 주요 업데이트 (`v1.9.2` · 33·34차 통합 정밀 검수 7건 수정)
- **1. 45초 연속 스캔 `1024`탭 통일 · 다중일 이력 보호 · `< 185 Hz` 풀밴드 저역 접합 (`Source/Measure.h`, `Source/XtcDesign.h`):**
  - 45초 연속 스캔의 단기 창 길이를 `빠른 정면`·`9자세`와 동일한 `1024 × scale`로 통일하고, 기존 `512`탭 스캔 파일과 혼용될 때도 `adoptMeasurement`·`room-history.bin`이 무손실 제로패딩으로 승격해 다중일 이력과 스캔 자세가 유실되지 않도록 보호했습니다.
  - `90 Hz–16 kHz` 마이크로스윕의 `< 110–185 Hz` 저역에 정면 풀밴드(`20 Hz–20 kHz`) 평균을 제로페이즈 접합하고, `XTRH v2` 다중일 포즈 매칭을 4D 유사도(`>= 0.86`)로 일반화했습니다.
- **2. 오프센터 `XTPM` 자세 `142 ms` 확장 저역 일관성 & `Split-Band POCS` 저역 증분 격리 (`Source/Measure.h`, `Source/XtcDesign.h`):**
  - 신규 `9자세`·`연속 스캔` 오프센터 포즈에도 `142 ms` 확장 저역 솔버(`extendedBass = true`)를 일관 적용하고, 구형 `LF03/LF04` 파일(`preLF05`)은 `155–235 Hz`까지 정면 `LF05` 룸모드 꼬리를 자연 계승합니다.
  - `firFromBand`의 고역 전용 POCS 패스에서 증분을 `(1 - wLpSplit)` / `wLpSplit`으로 엄격 격리해, `hHi`(`0..127` 절단 분기)로의 `< 300 Hz` 저역 누출을 원천 차단(`−40 dB` 이하)하고 `hLo > 1.7 kHz` 고역 투명도를 높였습니다.
- **3. 45초 스캔 정면 원점 차감 · 평균 중심 반각 회귀 · 미러 자동 복원 · 미보정 웹캠 4D 깊이 복원 (`Source/Measure.h`, `Source/MeasurePanel.cpp`):**
  - 시작·마무리 정면 웹캠 좌표를 전 프레임에서 차감하고 평균 중심 공분산(`covXY / 2varX`)으로 영점 오프셋에 무관한 스피커 반각을 추정하며, 프리미러 웹캠(`covXY < -0.20 varX`)의 좌우 반전 앵커를 자동 복원합니다. 미보정(`!hasCalZero`) 웹캠에서도 `computeMetricPose`로 실시간 `z` 깊이를 정상 복원하고 스캔 완료 시 영점·기준 얼굴 템플릿을 자동 저장합니다.
- **4. `PoseBlend` 연속 워터필링 Top-8 투영 & `XTCR` 2차 폐루프 `LF05` 완전 정합 (`Source/DynamicConvolver.h`, `Source/ClosedLoop.h`, `Source/XtcDesign.h`, `Source/Measure.h`):**
  - Top-8 활성 앵커 절단에 9순위 가중치 차감 워터필링(`max(0, w - w_9th)`)을 적용해 8·9위 경계의 계단 점프(`7.3% → 1.2%`)를 제거했습니다.
  - `readXtch` 중첩 트레일러 파서를 평탄화하고 구 `LF04` 캐시를 `cachedTagLegacy = true`로 정확히 구분해 `ClosedLoop.h`가 라이브 `LF05`(`145 ms` 창) 및 런타임 설정(`AllPass / DeepBass / 다중일 / 스피커 배치`)과 `1:1` 정합되게 수정했으며, `XTCR` 보정을 오프센터 포즈 뱅크에도 연속 전파하고 메인 분리도 곡선의 허위 하락을 해소했습니다.

## 2026-12-28 주요 업데이트 (`v1.9.1` · 방 음향 진단 `RoomXRay v2` & 5대 항목 방 점수 정밀화)
- **1. 마이크·서브우퍼 EQ 불변 1/3옥타브 `DRR` & 인과 `Schroeder T15` 잔향 시간 (`Source/RoomXRay.h`):**
  - 기존 광대역 직접음 비(`1.0 ms`)는 서브우퍼 저역 군지연과 이어폰 삽입 고역 편차에 흔들려 60초 간격 동일 방 측정에서도 좌우 비대칭이 `2.3 dB` 부호 반전되던 한계가 있었습니다.
  - 시간창 분할(`1.50 ms` 직접음 경계) 후 `400–4000 Hz` 11개 1/3옥타브 대역별 직접음/반사음 비를 프리-직접음 잡음 제거와 함께 평균해 마이크·스피커 음색 편차를 원천 소거했습니다(4일 8회 동일 방 반복 표준편차 **`0.65 → 0.23 dB`**, 2.8배 정밀화, 60초 재측정 부호 반전 `0`). 4차 인과 버터워스 대역통과 기반 **`Schroeder T15` 잔향 시간(`ms`)**과 **반대쪽 귀(`LR/RL`) 초기 반사 비**도 함께 추출합니다.
- **2. `GCC-PHAT` 도착 시간차 · 4채널 코히런트 반사체 지도 · 연속 저역 룸모드 지표 (`Source/RoomXRay.h`):**
  - `300–4000 Hz` `GCC-PHAT`으로 좌우 도착 시간차 정밀도를 단일 샘플 피크 오차(`최대 15.3 μs`)에서 **`< 0.1 μs`** 수준으로 개선하고, 4채널(`LL, RR, LR, RL`) 복소 해석 신호와 스윕 간 코히런스 게이팅으로 잡음 스파이크를 배제하며, `35–230 Hz` 연속 저역 거칠기와 `45–220 Hz` 좌우 저역 비대칭으로 Dirac ART ON/OFF 및 룸모드 공진을 뚜렷하게 변별합니다.
- **3. 반대귀 직접음 피크 보호 기반 What-If 시뮬레이터 & 5대 항목 방 점수 UI (`Source/RoomXRay.h`, `Source/PluginEditor.cpp`):**
  - 머리 그림자로 직접음이 작은 반대귀 채널에서 `+3..6 ms` 반사음으로 피크가 점프하던 버그를 물리 ITD 범위(`[+0.04, +0.85 ms]`) 제한과 `1.20 ms` 직접음 HRTF 보호 창으로 해결해, 12개 실측 거실 녹음 `12/12` 전수에서 물리 흡음 시 양(+)의 개선 예측을 달성했습니다.
  - **5대 항목 교정 방 점수(`0–100점`):** `직접 명확도(26) + 초기·반대귀 반사(24) + 좌우 대칭(18) + 저역 평탄·대칭(16) + 실측 XTC 잠재력(16)` 합산 점수를 `[방 진단]` 상단에 항상 표시(다중일 기록 존재 시에도 숨김 없음)하고 5대 세부 점수·`T15` 잔향·`일관성`·툴팁을 한눈에 확인할 수 있게 개선했습니다.

## 2026-12-28 주요 업데이트 (`v1.9.0` · 주파수 분리 무지연 프리-딜레이 복원 + 8192탭 저역 룸모드 꼬리 · 45초 연속 스캔 현장 보강)
- **1. 주파수 분리 무지연 프리-딜레이 복원(Split-Band Disjoint Pre-Delay POCS) + `8192탭 (171 ms)` 저역 룸모드 꼬리 (`LF05`, `Source/XtcDesign.h`, `Source/DynamicConvolver.h`, `Source/PluginProcessor.cpp`):**
  - 기존 직렬 구조에서는 저역 전용 파면 정렬(`SpeakerWavefrontTracker`)이 요구하는 `128샘플(2.67 ms)` 룩어헤드를 확보하기 위해 사이드 필터 앞쪽 `128샘플`을 절단해 실제 저역 모델링 지연이 `5.33 ms`로 축소되어 있었습니다.
  - 이를 근본적으로 해결하기 위해 `XtcDesign` POCS 단계에서 사이드 필터를 `< 350–600 Hz` 저역 분기(`hdBass`, `8 ms` 전체 프리-딜레이 `fadeIn 1.0 ms` + `8192탭 171 ms` 룸모드 꼬리, 대역 독립 동결 POCS)와 `> 350–600 Hz` 중고역 분기(`0..127샘플` 완전 `0`)로 직교 분리하고, 기존 `bassConvolver` → `bassTracker` 경로를 순수 인과 `32탭` 카이저-싱크(`0샘플` 룩어헤드, `0.000 dB` 단위 이득)로 구동해 추가 컨볼버·트래커·지연(`9.50 ms` 유지) **`0`**으로 **절단 손실 `−184 dB` (`x = 0 cm` 라이브 오차 `2.2e-08`)**, **`> 1.9 kHz` 고역 투명도 `−74 dB`**, **오디오 처리 `0.95%` CPU**를 달성했습니다.
  - 기존 측정 파일(`XTCL`, `150 ms`)에서 정확한 2의 거듭제곱 `1500 Hz` 다운샘플(`DECb = 32×scale`, `Nb = 512`, `Tb = 256`, 모든 샘플레이트 FFT 빈 오차 `0`) ADMM 솔버로 `42–235 Hz` 저역 룸모드 꼬리(`142 ms`)를 확장해, **4일 8개 실측 거실 세션 `v1.8.0` 원본 대비 1:1 라이브 등가 교차 검증(56개 미학습 쌍, 145 ms 전체 잔향, `envErr +0.02 dB`, `hLo > 1.7 kHz` 누설 `−65.7 dB`):** 미측정 다른 날 **`60–160 Hz +0.98 dB` (`10.54 → 11.52 dB`, `8/8` 전승)** · **`100–250 Hz +0.54 dB` (`11.25 → 11.79 dB`, `8/8` 전승)** · **`125–400 Hz +0.43 dB` (`13.57 → 14.00 dB`)** · **`250–1000 Hz +0.20 dB` (`13.32 → 13.52 dB`)**(당일 `60–160 Hz +1.20 dB`, `100–250 Hz +0.85 dB`, `125–400 Hz +1.13 dB`, `250–1000 Hz +0.65 dB`)를 달성했습니다. 기존 `LF04` 측정 파일도 재측정 없이 자동 업그레이드되며 `XTPM`·`XTCR`이 그대로 보존됩니다.
- **2. 45초 3D 연속 스캔 도플러 게이트 현장 튜닝 & 스피커 반각 자동 자가 치유 (`Source/Measure.h`, `Source/PluginProcessor.cpp`):**
  - 실제 사람 움직임 스캔 데이터 기반으로 45초 연속 스캔 도플러 허용폭을 `(3.2 / 3.0 / 4.2 cm, 6.5°) → (4.5 / 3.8 / 5.5 cm, 9.0°)`로 정교화해 유효 프레임 수집률을 `13→17 / 24`, `7→10 / 24`로 높였습니다.
  - 좁은 좌우 폭에서 45초 스캔이 스피커 반각을 얕게 오추정(`17.1°`)하던 조건을 보강해, 횡방향 기울기 추정은 `유효 ≥ 7프레임 · 좌우 폭 ≥ 14 cm · sum(x²) ≥ 180 · Woodworth ITD와 ±12° 이내`일 때만 채택하고 그 외에는 정면 Woodworth ITD 반각으로 안전 폴백합니다. 또한 기존 `v1.8.0` 연속 스캔 파일에 오추정된 반각이 저장되어 있더라도 로드 시 정면 ITD와 `> 10°` 어긋나면 자동 자가 치유합니다.

## 2026-12-28 주요 업데이트 (`v1.8.0` · 32자세 적응형 4D 크리깅 · 45초 3D 연속 공간 스캔 · 원클릭 2차 폐루프 정밀 보정)
- **1. 32자세 적응형 고밀도 4D 크리깅 & Top-8 희소 동적 컨볼버 (`Source/DynamicConvolver.h`, `Source/XtcDesign.h`):**
  - 오프센터 포즈 뱅크 용량을 `8 → 32자세`로 확장하고, 고밀도 스캔 앵커(`9–32자세`)에서는 최근접 4D 거리 중앙값에 따라 크리깅 커널 도달 반경을 자동 조율(`reachScale 0.55–1.00`, 기존 `≤ 8자세`는 `1.000` 비트 동일)합니다.
  - 실시간 오디오 스레드에서는 가장 기여도가 큰 **상위 `8`개 활성 앵커만 희소 혼합(`Top-8 Sparse Cap`)** 하고 스테이지 버퍼를 실제 적재 자세 수에 맞춰 비오디오 스레드에서 지연 할당해, `32자세` 적재 시에도 오디오 CPU·지연(`9.50 ms`) 증가가 `0`이며 메모리 점유를 5배 절감했습니다.
  - *(실측 벤치마크 검증)* 실제 거실 측정(`ears.xtch`)에서 단순 스칼라 저역 지연 이동과 블라인드 크기 부스트는 `Shift/Lean` 교차검증에서 `−0.45 ~ −1.04 dB` 역효과를 냈고, 대신 앵커 밀도를 높이는 고밀도 4D 크리깅이 성긴 자세 사이 `+5.4 dB` 간극을 직접 메우는 최적 해법임을 확인했습니다.
- **2. 원클릭 2차 폐루프 코히런트 ILC 잔차 보정 (`"XTCR"` 가역 트레일러 · `Source/ClosedLoop.h`, `Source/MeasurePanel.cpp` `[2차 보정]` 탭):**
  - 기존 2026-12-24 구형 `T · C0⁻¹` 덮어쓰기 방식의 노치 증폭·단일 착석 과적합 한계를 극복하기 위해 **`C0⁻¹` 나눗셈 없이** 2회 폐루프 실측 응답(`T0, T1`)에서 직접 곱셈형 잔차 보정기 `ΔC(f)`를 풉니다.
  - 2회 스윕 간 교차 코히런스(`coh²`) 게이팅, `1/3`옥타브 스무딩, 감쇠(`β = 0.65`), 엄격한 대역 제한(`80–1250 Hz ±2.5 dB` · `1.45–4.5 kHz` 순수 올패스 `|Δ| = 1.000`), 그리고 **쌍 교차검증(Pair 0→1 / Pair 1→0 LODO `≥ +0.20 dB`)** 을 통과한 경우에만 적용합니다.
  - 원본 `front`·`longFront`·`XTPM`·`room-history.bin`을 전혀 건드리지 않는 **가역 `"XTCR"` 트레일러**로 저장하고 `XtcDesign::design()`에서 정확한 `2×2` 종속 결합(`L = R` 센터 `0.000 dB` 순수 지연, 추가 지연 `0 ms`)을 수행하며, `[2차 보정]` 탭의 **`[보정 지우기]`** 로 언제든 원본 1차 필터로 즉시 되돌릴 수 있습니다.
- **3. 45초 자유 이동 3D 연속 공간 스캔 (`Protocol::continuousScan` · `Source/Measure.h`, `Source/MeasurePanel.cpp` `[연속 스캔]` 탭):**
  - 시작·마무리 정면 풀밴드 기준음(`20 Hz–20 kHz`, `1.9 s` × 2회 → `150 ms` 방 분석 + 시계 오차 `ppm` 정밀 보정) 사이에 `24`개 초단기 교차 마이크로 스윕(`0.52 s`, `90 Hz–16 kHz`, 처리 이득 `+44 dB`, 2차 하모닉 `−70 ms` 완전 분리)을 배치해 약 45초 동안 고개와 몸을 자유롭게 움직이며 3D 음향 지도를 스캔합니다.
  - 실시간 웹캠 4D 궤적과 동기화해 빠른 이동 프레임(도플러·L-R 위치 편차 `> 3.2 cm / 6.5°`)과 잡음 프레임(`SNR < 22 dB`)을 자동 배제한 뒤, **4D 최원점 추출(Farthest-Point Distillation)** 과 근접 프레임 코히런트 평균으로 최대 **`24`개 고밀도 4D 앵커**를 추출해 `XTPM v3`로 저장하고 측정 패널에 라이브 2D 커버리지 레이더를 표시합니다.

## 2026-12-28 주요 업데이트 (`v1.7.1` · 32차 정밀 검수 4건 수정)
- **1. 15초 빠른 정면 측정 스피커 반각 자동 저장 & 구버전 수동 배치 플래그 자동 복구 (`Source/MeasurePanel.cpp`, `Source/PluginProcessor.cpp`):** 15초 빠른 정면 측정 후 `[이 측정값 쓰기]` 시 ITD로 추정된 스피커 반각을 기존 측정 거리와 함께 `.cfg`에 자동 저장하고, 구버전 `speaker_geom_manual=1`이 남아 있는 업그레이드 환경에서도 측정된 자동 스피커 배치로 자동 복구합니다.
- **2. `LFC1` `FitCache` v2(`baseL/baseR` 동반 저장) & 다중일 `1.55–5.2 kHz` 위상 정합 (`Source/XtcDesign.h`):** `LFC1` 캐시 포맷을 v1 하위 호환 v2로 확장해 6 ms 직접음 역필터(`baseL/baseR`)를 함께 캐시함으로써 슬롯 포화와 중복 연산을 제거하고, 다중일 혼합(`roomInvariantMix`) 시 `1.55–5.2 kHz` 직접음 위상도 동일한 비율로 혼합해 교차 대역 위상 연속성을 맞췄습니다.
- **3. 내 방 음향 X-Ray 진단기 4중 정밀도 교정 (`Source/RoomXRay.h`):** ISO 3382 선행 에지 직접음 피크 검출(이도 공진 2차 로브 점프 방지), 채널별 고유 직접음 피크 기반 반대쪽 귀 보호, `320–640 Hz` 다공성 흡음 대역 분리 및 자연 착석 편차(`±45 μs`) 기반 What-If 시뮬레이터, 룸모드 FFT 스위프별 정렬·`15 ms` 코사인 테이퍼를 적용했습니다.
- **4. 실시간 음장 HUD 유휴 감쇠 & `역위상 보호` 무음 슬립 허용 (`Source/PluginProcessor.h/.cpp`, `Source/ContentPhaseGuard.h`):** 슬립 또는 `-80 dBFS` 이하 유휴 대역에서 `bandCorr / bandPan / bandWidth`가 잔상으로 고정되지 않고 자연 복귀(`corr → +1`, `pan/width → 0`)하도록 수정하고, `역위상 보호`가 켜진 상태에서도 모든 대역이 완전히 가라앉으면(`isSettledIdle()`) 디지털 무음 슬립 진입을 허용합니다.

## 2026-12-28 주요 업데이트 (`v1.7.0` · 내 방 음향 X-Ray 진단기 & 실시간 음장 레이더 HUD)
- **1. 내 방 음향 X-Ray 진단기 & 가상 개선 시뮬레이터 (`Source/RoomXRay.h` · 좌측 `[방 진단]` 탭):**
  - 추가 측정이나 방 치수 입력 없이 이미 측정된 `150 ms` 귀 응답(`XTCL`)에서 **직접음 대 반사음 비(DRR)**, **두 스피커 도착 지연 및 좌석 중심 편차(`cm`)**, **좌/우 힐베르트 해석 포락선 반사 타임라인(ETC `0–25 ms`)**, **주요 초기 반사체(책상·측면 근접·천장/바닥·뒷벽 거리 및 세기)**, **저역 정재파 룸모드(`30–320 Hz`)**, **`room-history.bin` 대비 다중일 방 일관성(%)**을 자동 추출합니다.
  - **8상태 물리 가상 개선 시뮬레이터:** `측면 반사 흡음 (−10 dB)` · `천장·책상 억제 (−10 dB)` · `좌석 중앙 정렬 (0 cm)` 조합을 클릭하면 사용자의 실제 `150 ms` 방 응답에 물리적 감쇠/정렬을 적용해 교차검증(`2×2` XTC) 기반 핵심(`250–1000 Hz`)·고역(`1.0–4.5 kHz`) 예상 분리도 개선 폭을 즉시 보여 줍니다.
  - 지연 계산·메모이제이션 캐시 구조로 Equalizer APO 패널 웜 오픈 시간(`~15 ms`)과 `audiodg.exe` CPU에 미치는 영향이 **`0`**입니다.
- **2. 실시간 음장 레이더 & 대역별 분리도 HUD (`Source/EngineBridge.h` v4 · 우측 `[음장]` 탭):**
  - 기존 `512 B` 락프리 공유메모리(`LucidField-live-v4.bin`) 여유 영역에 무할당 3대역(`60–250 Hz` · `250–1.6 kHz` · `1.6–5.2 kHz`) 레벨·패닝·음장 폭·위상 상관과 9섹터 음상 각도 분포를 추가했습니다(유휴 시 슬립 자동 정지, 활성 CPU 증가 `< 0.02%`).
  - **±90° 실시간 바이노럴 음장 아크 레이더:** 실제 스피커 각도(점선) 바깥으로 XTC가 음상을 확장하는 모습과 저·중·고역 음상 중심을 라이브로 표시하며, XTC를 끄면 음상이 스피커 삼각형 안쪽으로 수축되는 변화를 눈으로 확인할 수 있습니다.
  - **머리 위치·헤드트래킹 연동 대역별 실효 분리도 막대:** 현재 재생 음악과 실시간 머리 위치(`x, z, yaw`)·헤드트래킹 보정 상태를 반영한 3대역 실효 분리도(`dB`), 음장 폭(`%`), 위상 상관(`r`)을 표시합니다.

## 2026-12-28 주요 업데이트 (`v1.6.0` · `LF06` 코어 음향 엔진 업그레이드)
- **1. 하이브리드 `6 ms` 직접음 무착색 올패스 고역 확장 (`1.25 → 5.2 kHz`, `|H| = 1.000`, 추가 지연 `0 ms`):**
  - `1.25–1.55 kHz`는 기존 `60 ms` 방 반사 코히런스 위상을 유지하고, `1.55–2.1 kHz`에서 귀별(`L/R` 독립) **`6 ms` 직접음 역필터 위상과 코히런스(`coh²`)로 부드럽게 전환해 `5.2 kHz`까지** 순수 올패스 위상 상쇄를 확장했습니다.
  - 5일 교차 검증(LODO)에서 `0.00 dB` 고역 착색과 `−71.1 dB` 프리링잉을 그대로 지키면서 당일 `6 ms` 직접음 **`1.6–2.5 kHz +1.00 dB` / `2.5–4.5 kHz +0.78 dB`**, 미측정 다음 날(LODO)에도 `6 ms` **`+0.39 / +0.51 dB`** · `60 ms` **`+0.10 / +0.20 dB`**의 전 대역 향상을 확인했습니다. 모든 오프센터 포즈(`XTPM`·회전·`Analytic Z`)도 정면의 `5.2 kHz` 실현 위상에 연속 정합되어 머리 이동 중 빗살 노치가 `0`입니다.
- **2. 다중일 전 자세(All-Pose) 불변 뱅크 (`room-history.bin` · `"XTRH"` v2, v1 완전 하위 호환):**
  - 정면(`Front`)뿐 아니라 같은 스피커 배치(`matchSetups ≥ 0.82`)에서 측정한 과거 `XTPM` 오프센터 자세 스펙트럼까지 `room-history.bin` v2에 함께 보관합니다. 기존 `XTRH v1` 기록도 손실 없이 그대로 읽습니다.
  - 측정 후 경과 시간(`roomInvariantMix`)에 따라 각 오프센터 자세의 **`< 220 Hz` 저역은 최신 측정 100%를 유지**하고 **`> 350 Hz`만 좌석 도착 지연(`shiftSpeakerLag`)을 맞춘 다중일 평균과 혼합**해, 5개 오프센터 자세 3일 교차 검증 `5/5` 전승(`250–1000 Hz +0.91 dB`, `1.0–1.25 kHz +0.80 dB`)을 달성했습니다.
- **3. 무지연 증가 `4×` 오버샘플 트루피크(`dBTP`) 리미터 (`Source/Limiter.h`, 총 지연 `9.50 ms` 유지):**
  - 8탭/위상 카이저-싱크(`β = 6.0`, `Fs/4` 오차 `+0.001 dB`) `4×` 폴리페이즈 인터샘플 피크 검출기의 3샘플 군지연을 기존 `1.5 ms` 룩어헤드 창 내부에 완전히 흡수해 **추가 지연 `0.00 ms` (`456샘플 @ 48 kHz`)**로 DAC 인터샘플 클리핑(`+0.4 ~ +6.1 dBTP`)을 차단합니다.
  - 정확한 수학적 $L_1$ 상한(`1.60`) 기반 유니티 유휴 고속 경로를 유지해 일반 음량 재생과 벤치마크 CPU 부담 증가가 **`0%`**이며, 천장 아래 신호는 `0.000` 순수 지연 투명성을 100% 보존합니다.
- **Equalizer APO `GFC3` 교차 세션 권한 보호:** `audiodg.exe`(`LOCAL SERVICE`)가 실행 중일 때 `Editor.exe`가 `GFC3` 캐시를 덮어쓰지 않도록 보호하고 `LF06` 캐시 키로 자동 갱신되도록 정비했습니다.

## 2026-12-28 주요 업데이트 (`v1.5.4` · 스피커 배치 수동 입력 제거 및 측정 100% 자동 인식)
- **스피커 배치 수동 입력 메뉴·프롬프트 완전 제거:** 프로필 메뉴의 `"스피커 배치"` 하위 메뉴 및 직접 입력 창을 제거해 불필요한 수동 설정 없이 귀 측정만으로 스피커 반각과 거리가 100% 자동 인식·적용되도록 단순화했습니다.
- **측정 시 항상 자동 인식 강제 적용:** 9자세 측정(음향 경로합 + 전진 ITD 삼각측량)과 15초 빠른 정면 측정(정면 ITD Woodworth 각도 추정) 모두 기존 수동 플래그에 가로막히지 않고 측정 즉시 자동 인식값으로 갱신·미리듣기·저장되며, `[위치]` 레이더 스피커 툴팁에서 자동 인식된 각도와 거리를 읽기 전용으로 확인할 수 있습니다.

## 2026-12-28 주요 업데이트 (`v1.5.3` · Equalizer APO CPU `30.9% → 0.35%` 복구 및 전면 CPU 최적화)
- **Equalizer APO `Editor.exe` 분석 패널 CPU 급증(`21~31% → ~0.35%`) 해결:** UI 전용 프로세스(`EqualizerAPOHost.exe --edit-pipe`)와 분석 패널 호스트(`Editor.exe`)를 분리하고, `LucidField-curves-v1.bin` (`GFC3`)에 정면 4096탭 FIR을 함께 캐시해 `Editor.exe`의 `prepareToPlay()`(`Init` 타이머, `~6 ms`)에서 즉시 적재하도록 변경했습니다. `processBlock()` 내부 지연 초기화를 제거해 Equalizer APO CPU 표시치가 `~0.35%`로 복구되며 `"패널 열기"` 즉시 오픈도 그대로 유지됩니다.
- **오디오 엔진(`audiodg.exe`) SSE2 벡터화 & 무음·모노 비트 일치 슬립 게이트:** `DynamicSideConvolver` 직접 탭(`evalDirectHead`)과 `SpeakerWavefrontTracker` 저역 파면 정렬(`processLowOnly`)에 SSE2 벡터화·정적 테이블 캐시·사전 보간을 적용하고, `LookaheadLimiter`의 정수 나눗셈(`%`) 제거 및 유니티 유휴 고속 경로로 활성 DSP CPU를 **3배 이상** 줄였습니다. 잔향 소진 후 무음·순수 모노(`L = R`) 구간에서 컨볼버·파면 추적기를 자동 슬립시키고 첫 비영 샘플에서 `0.00e+00` 비트 일치로 즉시 복귀해 유휴 CPU를 대폭 절감했습니다.
- **헤드트래커(`LucidFieldTracker.exe`) 상시 CPU 3배+ 절감:** 착석 미세 움직임 구간에서 `9×9` 전수 탐색 대신 5점 센터-다이아몬드 조기 종료 + SSE2 ZNCC를 적용(급회전 시 자동 전수 폴백)하고, 3D `HeadFit` 안정 잠금 시 미사용 실루엣·예비 뷰 반복·비동기 WinRT `FaceDetector` 주기를 적응형으로 완화했으며, 1초마다 반복되던 `1.46 MB` `.xtch` 파일 전체 재해싱을 `(경로, 크기, 수정시각)` 캐시로 제거했습니다.

## 2026-12-27 주요 업데이트 (`v1.5.2` · Equalizer APO 패널 즉시 오픈 & 리로드 가속)
- **Equalizer APO `"패널 열기"` 논블로킹 즉시 오픈 (`5.3~10.6초 → ~31 ms`, 설계 블로킹 `0 ms`):** `audiodg.exe`·패널이 `redesign()` 완료 시 신호 폴더(`LucidField-curves-v1.bin`, `GFC2` ~7 KB)에 240점 응답 곡선·3D 레이더 앵커 좌표·측정 시각(`measEpochMs`)·파일 지문(`seatEarsId`)을 기록합니다. 다음 패널 오픈 시 상태 키와 연령 램프가 일치하면 `xtc::design()`과 1.46 MB `.xtch` 재로드를 건너뛰어 첫 프레임부터 그래프·레이더를 즉시 표시하며, 콜드 캐시 미스 시에도 UI 스레드 블로킹 `0 ms`로 창을 띄우고 `curvesOnly` 경량 경로(`~120 ms`, 곡선 오차 `0.000002 dB`)로 백그라운드에서 계산합니다.
- **신호 폴더 6슬롯 영구 `FitCache` (`LucidField-fitcache-v1.bin`, `LFC1`) & `audiodg.exe` 리로드 `6.1배` 가속:** Equalizer APO `config` 폴더를 건드리지 않는 신호 폴더에 128비트 키 기반 6슬롯 `fitLong` 스펙트럼 캐시를 저장해 구형 `LF03` 업그레이드·다중일 `room-history.bin` 불변 코어·`13.5 ms` 모드(`delay48k = 576`) 전환을 `0.4 ms` 만에 복원합니다. 사문화된 초기 `firFrom` 중복 투영을 제거하고 `sideTone` 선행 프로브 패스를 최적화해 `audiodg.exe` 전체 8자세 리로드를 `5.3초 → 0.87초`(`maxFirErr 7.45e-09`)로 단축했습니다.
- **Equalizer APO 분석 패널(`activeEditors == 0`) 지연 오디오 초기화 및 안전 보강:** 패널 오픈 시 오디오 버퍼 할당과 이중 `redesign(true)`을 제거하면서도 Equalizer APO `Editor.exe`의 분석 패널이 `processBlock`을 호출할 때는 첫 블록에서 안전하게 지연 초기화하도록 보호했고, 단귀/비-`perEar` 측정의 빈 `spkDR` 직렬화 및 온디맨드 토글·`귀로 맞추기`·`스피커 배치 자동` 지연 로드를 보장했습니다.

## 2026-12-27 주요 업데이트 (`v1.5.1` · `LF05` 정밀 보강)
- **오프센터 포즈 올패스 위상 정합 & `Analytic Z` 미세 방 반사 워핑 안정화:** 정면(`Center`)과 모든 오프센터 포즈(`XTPM`·회전·`Analytic Z`)가 `1.25–2.6 kHz` 올패스 위상 꼬리를 단위 원판 볼록 결합으로 연속 일치시켜, 머리 이동 중 포즈 보간 시 발생하던 역상 빗살 노치를 제거했습니다. `Analytic Z`는 `500–900 Hz` 위에서 `1/3`옥타브 직접음 추세만 워핑하고 정면 `sideTone` 보상을 승계해 기대기·앞숙임 음색 단차를 없앴습니다.
- **다중일 `room-history.bin` 프로필 격리·재배치 필터·좌석 지연 정렬·자동 연령 갱신:** 프로필 전환 시 프로필별 `room-history.bin`을 격리·복원하고 새 프로필 저장 시 단일 세션으로 초기화합니다. 로드 시 `matchSetups(≥ 0.82)` 유사도 검증으로 9자세 재배치 구 기록을 자동 배제하고, 과거 세션 우측 스피커 IR을 현재 착석 지연(`speakerLagUs`)에 맞춰 정렬한 뒤 상주 엔진(`AUDIODG.EXE`)에서도 60초 주기로 측정 경과 시간 기반 `roomInvariantMix`를 자동 갱신합니다.
- **`9.5 ms ↔ 13.5 ms` 원자적 뱅크 커밋 & 스레드 안전 지연 통보:** `bassBank`를 사전 계산한 뒤 `dynamicConvolver`·`bassConvolver`·`centreDelay`를 공백 없이 연속 교체해 전환 순간 채널 어긋남을 막고, GUI DAW 호스트의 `setLatencySamples()`를 메시지 스레드 `callAsync`로 안전하게 디스패치합니다. `ClosedLoop.h`의 구형 `LF03` 캐시 가드도 보강했습니다.
- **시스템 트레이 착석 코치 신뢰 깊이·`SeatZero` 일치 및 히스테리시스:** 트레이 툴팁이 에디터 3D 레이더·오디오 엔진과 동일한 `trustedDepthConcordantCm` + `trustedLateralCm` + `SeatZero` 기준점을 공유하고 `0.6 cm` 히스테리시스를 적용해 고개 숙임 오경보와 툴팁 깜빡임을 제거했습니다.

## 2026-12-27 주요 업데이트 (`v1.5.0` · `LF05`)
- **1. 코히런스 게이트 무착색 올패스 고역 확장 (`1.25–2.6 kHz`, 기본 ON, 무지연 증가):**
  - 두 차례 정면 스윕(`MyEars-1` ↔ `MyEars-5`) 간의 주파수별 코히런스 `coh²(f)`가 높은 빈에서만 사이드 크기 응답을 **`|H| = 1.000` (`0.00 dB` 착색 없음)**으로 유지한 채 위상 상쇄를 `1.6–2.6 kHz`까지 확장합니다.
  - 5일 9자세 실측 데이터 검증에서 `1.25–2.5 kHz` 평균 분리도 **`+3.07 dB`**(`1.25–1.6 kHz` **`+5.90 dB`**), 6 ms 직접음 **`+3.77 dB`** 향상을 추가 지연 `0.00 ms`와 `0.00 dB` 고역 착색으로 달성했습니다.
  - 프로필 메뉴 및 시스템 트레이에서 **`고역 위상 확장 (1.25–2.6 kHz)`** 을 실시간 켜고 끌 수 있습니다(`LucidField-allpass.flag`).
- **2. 연령 감응 주파수 선택적 다중일 방 불변 코어 (`room-history.bin` · `"XTRH"` v1):**
  - 같은 스피커 배치에서 측정할 때마다 정면 측정 쌍을 최대 4회까지 자동 보관하고, 측정 후 `6–18시간`이 지나 방·체온·마이크 미세 변동이 쌓이면 **`< 220 Hz` 저역은 최신 1회 100% 유지**하면서 **`> 350 Hz` 중·고역만 다중일 불변 코어를 점진적으로 혼합**합니다.
  - 5일 교차 검증(측정하지 않은 날 테스트) 5/5 전승으로 `250–1000 Hz` **`+1.57 dB`**, `1.0–1.25 kHz` **`+1.96 dB`**을 저역 손실 `0.00 dB`로 확보했습니다. 스피커 배치가 바뀌면 기록을 자동 초기화합니다.
- **3. 해석적 Z-깊이 주파수 워핑 & 중복 자세 자동 대체:**
  - `15초 빠른 정면`처럼 오프센터 `XTPM`이 없는 파일에서도 Woodworth 각도-주파수 워핑(`H(f · R(z))`)으로 `앞숙임(+15 cm)`·`책상(+29 cm)`·`기대기(−12 cm)` 가상 앵커를 자동 생성해 정면 단독 대비 전진 자세 `1.0–1.25 kHz` 분리도를 **`+4.00 ~ +4.32 dB`** 끌어올립니다.
  - 9자세 측정 중 정면과 거의 같은 위치에 찍힌 중복 자세(`maxLike ≥ 0.948`)는 크리깅 슬롯에서 자동 건너뛰고 해석적 `기대기(−12 cm)` 앵커로 채워 4D 보간 품질을 높입니다.
- **4. 초정밀 저역 `13.5 ms` 모드 토글 (`LucidField-deepbass.flag`, 기본 OFF = `9.5 ms`):**
  - 기본 `9.50 ms`(`456샘플`) 저지연을 유지하면서, 프로필 메뉴 또는 시스템 트레이에서 **`초정밀 저역 (지연 13.5 ms)`** 을 켜면 모델링 지연을 `8 → 12 ms`(`648샘플 @ 48 kHz`)로 끊김 없이 확장해 `100–250 Hz` **`+0.66 dB`**, `250–500 Hz` **`+0.55 dB`** 추가 분리도를 얻습니다.
- **5. 3D 스위트스팟 음향 등고선 레이더 & 실시간 착석 코치:**
  - `[위치]` 레이더에 측정 자리 기준 **`4 cm` 피크 / `9 cm` 핵심 스위트스팟 등고선**과 실측(채움 점)·해석적(빈 원) 포즈 앵커 위치를 함께 표시합니다.
  - 레이더 하단과 시스템 트레이 툴팁에 **`스위트스팟 정중앙`** 또는 **`정중앙까지 뒤로 5 cm`** 같은 실시간 착석 안내를 표시합니다.

## 2026-12-27 주요 업데이트 (`v1.4.0`)
- **`LF04` 코어 XTC 솔버 업그레이드 (총 지연 `9.50 ms` · 센터 `0.000 dB` · 최대 부스트 `+6 / +12 dB` 유지, 기존 `.xtch` 자동 업그레이드):**
  1. **극좌표 `crossToNatural` + `matchSideTone` `1000–1350 Hz` 이동:** `1.0–1.56 kHz` 자연 고음 전환 시 기존 선형 복소 혼합이 `+1.0`과 위상 상쇄 딥(`−2.4 ~ −5.0 dB`)을 만들던 결함을 크기·위상 분리 극좌표 전환으로 해소하고, 사이드 음색 보정 시작점을 `800 → 1000 Hz`로 옮겨 `800–1250 Hz` 분리도를 `+1.0 ~ +1.8 dB` 높이면서 `0.9–2.2 kHz` 음색 오차도 함께 줄였습니다.
  2. **비대칭 하한 `−9 dB` 완화 + 좌우 대칭 페널티 `symLambda = 0.005` 분리:** 스피커 최대 부스트(`+6 dB`, 저역 `+12 dB`)는 0 dB도 늘리지 않고 하한만 `−9 dB`(저역 하한 `−12 dB` 캡)로 풀어 비대칭 거실의 `500–800 Hz` 바닥 클램핑 병목을 해소했습니다(`+1.1 ~ +1.3 dB`).
  3. **인-솔버 `125–230 Hz` 저역 ITD 위상 정렬 (`+20°`):** `160 / 200 Hz` 대역에서 역전되어 있던 저역 귀 시간차(ITD)를 솔버 목표 위상에 직접 반영해 정방향 비율을 당일 `0% → 100%`, 다른 날 `33% → 79%`로 교정했습니다.
  4. **기존 `LF03` 측정 파일 무재측정 호환:** 기존 `.xtch`의 `XTCL`에서 정면 필터를 `LF04`로 자동 재설계하고, 7개 오프센터 `XTPM` 포즈는 저역 위상 연속성을 맞춰 그대로 보존합니다.
- **시스템 트레이 빠른 제어 (`LucidFieldTracker.exe` 내장):** 별도 앱이나 추가 프로세스 없이 Windows 작업 표시줄 트레이 아이콘에서 바로 **XTC 켜기/끄기**(에디터와 양방향 충돌 없는 8초 리스 동기화 및 외부 일시 정지 안내 정확화), **청취자 프로필 전환**, **지금 자리 영점(3초 카운트다운 · 웹캠 이동 시 잰 자리 자동 갱신)**, **헤드트래킹 켜기/끄기**, **깔끔한 종료**(헤드트래킹 비활성화 후 종료해 재기동 방지)를 제어할 수 있습니다. 미측정 초기 상태에서는 `귀 측정 필요`를 정확히 표시합니다.
- **스피커 배치 정밀 자동 추정 · `XTPG v2` 분리 저장 · 미리듣기 동기화:** 고정 프리셋 없이 9자세 측정에서 음향 경로합 깊이 안정화(`Shift-L/R` 요 얼굴폭 팽창·비광축 원점 오차 제거)와 전진 자세(`LeanFwd`/`Desk`) 순수 음향 ITD 삼각측량으로 웹캠 위치와 무관하게 스피커 반각(`10–50°`)과 거리(`55–360 cm`)를 자동 추정합니다. `.xtch`의 `XTPG v2` 트레일러에 필터 베이킹 배치와 순수 자동 추정치를 분리 저장해 수동 측정 뒤 자동 전환 시에도 정확히 복원하며, 구버전 수동 설정 마이그레이션·재배치 후 2자세 측정 갱신·`[미리 듣기]` 배치 동기화 및 `< 1.1 kHz` 2×2 뫼비우스 위상 보정을 지원합니다.
- **어두운 방·모니터 플리커 야간 추적 안정화 (`LumaStabilityGuard` + `DarkRoom` 히스테리시스):** 불 끈 방에서 화면 밝기가 급변할 때 카메라 자동노출(AE) 과도구간(`0.45초`) 동안 가로(`x`) 추적은 0 ms 반응성을 유지하면서 단안 깊이(`z`) 폭 출렁임과 온라인 형상/방지도 오염을 차단합니다. ROI 줌 전환 시 가짜 밝기 점프 오발을 막고 `dt` 기반 지수평활로 `15 fps` 저속 셔터에서도 빠르게 복귀하며, `DarkRoom` 12프레임 `blank` 히스테리시스로 짧은 암전 컷의 추적 이탈을 없앴습니다.

## 2026-12-26 주요 업데이트 (`v1.0.0`)
- **9자세 측정(등받이 기대기 추가) + 4D 크리깅 보간 (`x · y · z · yaw`):** `Recline` 9번째 자세를 추가해 뒤로 기대어 들을 때도 필터가 정확히 맞도록 4차원 보간으로 확장했고, 광축(`0.5`) 핀홀 높이 계산과 UI 닫힘 시 `AUDIODG.EXE` 높이 영점(`zeroCy`) 자동 동기화를 적용했습니다.
- **실시간 지연·CPU 최적화:** 트래커 `MF_LOW_LATENCY` + 100 ns 타임스탬프 기반 스무딩, `DynamicSideConvolver` 이중 뱅크 합산 처리(`processPair`) 및 스펙트럼 캐시 기준점 고정, 커널 디렉터리 감시(`FindFirstChangeNotificationW`)로 `AUDIODG.EXE` 블록 처리 부하와 토글 반응 속도를 크게 개선했습니다.
- **레이더 · 오디오 엔진 신뢰 깊이/좌우 정합 (`trustedDepthCm` / `trustedLateralCm`):** 원거리 조명·고개 회전에 따른 단안 얼굴 폭 흔들림이 레이더·엔진·효과 확인·귀로 맞추기·9자세 보정에 가짜 앞뒤·좌우 시차를 만들지 않도록 전 경로를 통일했습니다.
- **`역위상 보호` V7 (`Source/ContentPhaseGuard.h`):** 저역(`30–220 Hz`)·중역(`520/735/1040 Hz`) 모두에 무편향 반대칭 직교 교차상관 게이트를 적용해 데카트리 첼로(`2.55 ms`), Haas 베이스(`3.40 ms`), 연속 대역 바이노럴(`0.56 ms`), ORTF/AB(`0.80 ms`), 3센트 더블트랙 기타를 모두 `1.000`으로 통과시키고, 역위상 종료 후 와이드 스테레오 코러스 복귀를 `~0.9초`로 단축했습니다.
- **청취 습관 v2 & UI 정밀화:** 무음·이석 구간을 제외한 상호배타 착석 통계(`LucidField-habits.txt` v2), 최소 창(`820×510`) `[신호 모니터]`/`[위치]` 무겹침 레이아웃, `1080p` 고주사율 웹캠 원거리 재오픈 방지, 배포 스크립트(`install.ps1`·`install_eqapo.ps1`·`deploy_eqapo.ps1`) ZIP 폴더 자동 인식을 완료했습니다.

## 2026-12-25 귀를 잴 때 다른 소리가 섞이면 알아챈다
- **섞인 자세만 다시 잰다** (`Source/Measure.h`의 `overOtherSoundsDb`): 재는 도중에 켜진 기계 같은 소리가 네 자세를 덮었는데도 "좋음"이라고 한 일이 있었다. 모든 높이를 합치면 측정음이 33 dB 컸지만, 좌우를 나누는 데 쓰는 500–1000 Hz에서는 2–5 dB뿐이었다. 이제 250 Hz부터 2 kHz까지 세 옥타브를 따로 보고, 가장 나쁜 곳이 8.5 dB보다 낮으면 그 자세를 바로 한 번 더 잰다. 세 번 이어지면 멈추고 까닭을 말한다. 따로 녹음해서 재면 그 자세만 빼고 만든다.
- **멀쩡한 녹음을 "너무 커요"라고 하지 않는다**: 책상 쪽으로 다가간 자세에서 −0.5 dBFS까지 담겼을 뿐인데 다시 재라고 했다. 찌그러진 곳은 없었다. 이제 끝(−0.1 dBFS)에 닿았을 때만 말한다. 첫 자세가 너무 크면 바로 멈추는 것은 그대로다.
- 지난 실제 녹음 24개를 다시 읽어도 달라지는 귀 파일은 없다(17개가 만들어지고 모두 예전 판과 똑같다). 좋은 자세는 모두 11 dB가 넘었다. 소음이 섞인 실제 녹음 하나는 네 자세를 빼고 알리며, 그 필터는 다른 때 잰 귀에서 0.3 dB 깊어진다. 모의 방에서도 확인했다(`tests/guided_take_test.cpp`).
- **녹음을 다시 열 때**: 자세 하나가 통째로 비어 있어도 곁의 `자세_세션.txt`로 나머지를 읽는다. 웹캠이 머리를 못 본 녹음에도 `자세_세션.txt`를 남긴다(지금까지는 녹음 열 개가 지나면 다시 읽을 수 없었다).

## 2026-12-25 날이 밝거나 어두워져도 웹캠이 방을 알아본다
- **까닭**: 웹캠이 돌아가면 영점이 따라가는 것은 웹캠이 머리 뒤의 방을 알아보는 동안뿐이다(`tools/RoomKeeper.h`). 실제 기록을 보니 새벽 등불 아래에서 적은 방을 낮에는 거의 못 알아봤다(07:00–13:36의 87%). 달라진 빛은 얼굴이 보일 때만 배웠는데, 날이 밝는 동안 방에 아무도 없었다.
- **빈 방에서도 배운다**: 얼굴이 안 보인 지 1분이 지나면, 1분 사이에 그대로 있는 모서리를 더 적는다. 듣는 자리 둘레는 뺀다. 그린 방에서 밤에 영점을 누르고 아무도 없이 날이 밝은 뒤 웹캠을 돌리면, 영점이 예전 판은 6.2 cm, 새 판은 0.02 cm 어긋난다.
- **적게 보여도 알아본다**: 적어 둔 모서리가 제자리에서 맞는 수를 몇 cm 비킨 자리에서 우연히 맞는 수와 견준다. 실제 방에서 제자리가 80곳일 때 비킨 자리는 평균 3곳, 많아야 7곳이었다. 우연의 두 배를 넘고 8곳이 더 많으면 알아본다(예전에는 적어 둔 곳의 8%가 맞아야 했다). 그린 다른 방 6272번은 하나도 받아들이지 않았다.
- **웹캠이 돌았을 때도 적은 것으로 따라간다**(제미나이가 찾은 빈틈): 적어 둔 1000곳 가운데 60곳만 보이는 그린 방 64개에서 웹캠을 2–6도 돌리면 예전 규칙은 7번, 새 규칙은 54번 따라간다. 틀리게 따라간 것은 없다.
- **밤과 낮의 모서리를 1000곳까지 함께 간직한다**(예전 600곳). 가득 차면 세 시간씩 나눈 때 가운데 가장 많이 쌓인 때의 오래된 것부터 버린다. 실제 방에서는 낮 43분 만에 1000곳이 찼다. 가장 오래된 것부터 버리면 그 속도로 네 시간 뒤에 밤에만 보이는 모습이 모두 사라졌고, 이제 열 시간 뒤에도 240곳 가운데 144곳이 남는다(실제 속도로 돌려 본 셈).
- 웹캠이 켜지고 2초는 밝기가 자리 잡기를 기다린 뒤에 방을 본다.

## 2026-12-25 `빠른 정면`이 15초로 줄고, 쓰던 필터와 새 필터를 나란히 보여 준다
- **까닭**: 필터는 재고 나서 하루가 지나면 얕아진다. 실제 녹음끼리 견주면 한쪽 소리의 나뉨(250–1000 Hz)이 같은 저녁에는 16.1 dB, 다른 날에는 10.1 dB다. 필터 설계를 바꿔서는 0.8 dB 넘게 되찾지 못했고, 되찾는 길은 다시 재는 것뿐이었다. 그래서 다시 재는 일을 가볍게 했다.
- **녹음기를 USB로 연결해 두면** `시작`이 바로 그 녹음기로 잰다. `빠른 정면`은 시작부터 끝까지 15초쯤이다(웹캠 없이 20초, 지금까지는 40초). 웹캠이 듣는 자리에 가만히 앉은 것을 보면 바로 시작하고, 아직 책상 쪽에 있으면 뒤로 앉으라고 한 뒤 기다린다(10초가 지나면 그 자리에서 잰다).
- **측정음을 2.6초에서 1.2초로 줄여도 거의 잃지 않는다**: 실제 녹음의 소음을 그만큼 키워 견주면 나뉨이 18.3에서 18.1 dB로, 80–160 Hz는 12.4에서 11.9 dB로 바뀐다(최소제곱으로 푼 값).
- **다 재면 쓰던 필터와 새 필터가 방금 잰 귀에서 얼마나 새는지** 나란히 나온다. 어느 쪽도 스스로 재어 만든 소리로 점수를 매기지 않는다: 새 필터는 정면 한 번으로 만들어 다른 한 번으로 센다. 차이가 2 dB보다 작으면 바꾸지 않아도 된다고 말한다. 기록 폴더의 `분석 결과.txt`에도 남는다. 실제 녹음 11개를 서로 견주면 쓰던 필터는 같은 저녁 −16.1, 다른 날 −10.1, 새 필터는 −16.6 dB로 나온다.
- 재기 전에 문, 커튼, 책상, 의자를 음악 들을 때처럼 두라고 말한다. 잴 때와 들을 때가 다르면 셈으로는 문 2.7, 커튼 3.9, 책상 높이 10 cm에 5.4 dB를 잃는다.
- USB로 잰 녹음 옆에 측정음이 나온 때를 적어 둔다(`자세_세션.txt`). 며칠 뒤에도 `녹음 파일 열기`로 다시 읽을 수 있다.
- 예전 녹음 17개의 분석 결과와 `8자세`, 따로 녹음해서 재는 길은 그대로다. 모의 방에서 확인했고(`tests/guided_take_test.cpp`), 귀에 꽂고 재 본 것은 아직 아니다.

## 2026-12-25 귀를 재다가 소리가 끊기면 그 자세만 다시 잰다
- **USB로 재면 자세 하나가 끝날 때마다 바로 확인한다** (`Source/GuidedTake.h`): 소리가 끊겼거나 너무 크게 담겼으면, 또는 재는 사이에 머리가 1 cm나 3도 넘게 움직였으면 "그대로 한 번 더 잴게요"라고 하고 그 자세만 다시 잰다. 지금까지는 자세 하나만 끊겨도 2분짜리 녹음을 통째로 버렸다.
- **아무 소리도 녹음되지 않거나 마이크 하나가 빠졌으면 첫 자세에서 멈추고** 까닭을 말해 준다. 지금까지는 끝까지 잰 다음에야 알았다.
- **끝내 못 잰 자세는 빼고 나머지로 만든다**: 정면 한 번이 온전하고 자세가 셋 넘게 남으면 쓴다. 녹음 파일로 열 때도 같다. 실제 녹음 다섯 개에서 자세를 지워 보면 정면의 한쪽 소리 나뉨(250–1000 Hz)은 같은 저녁에 평균 0–0.7 dB(가장 나쁜 짝 1.9 dB) 줄고, 빠진 바로 그 자세로 움직이면 3–7 dB 준다.
- 온전한 녹음의 결과는 그대로다(실제 녹음 24개에서 예전 판과 똑같다). 다시 잴 필요는 없다.
- 모의 방과 실제 녹음, 들리지 않는 가상 케이블로 확인했다(`tests/guided_take_test.cpp`). 귀에 꽂고 재 본 것은 아직 아니다.
- **고개 각도를 크게 잘못 읽던 것을 고쳤다**: 영점을 누를 때 손 같은 것이 얼굴을 가리면 고개를 44도까지 틀리게 읽고 스스로 돌아오지 못했다. 이제 웹캠 영상을 거울처럼 뒤집어 견주어 고개의 정면을 다시 찾는다. 책상 쪽으로 나와 앉은 것을 "웹캠을 옮겼다"로 보던 것도 고쳤다.

## 2026-12-25 웹캠 거리를 입력하지 않는다
- **웹캠까지의 거리를 앱이 스스로 안다**: `카메라` 화면의 `거리`를 없앴다. 얼굴 찾기가 그리는 상자의 폭은 어른 얼굴에서 16.4 cm쯤이다(한 사용자를 75, 80, 180 cm에서 본 값 15.9, 16.9, 16.1 cm). 영점을 누를 때 얼굴이 그림에서 차지하는 폭으로 거리를 셈한다.
- **좌우는 얼굴이 자라서** 웹캠의 화각이 달라도 맞는다. 사람마다 얼굴 크기가 달라서 5% 안팎 틀릴 수 있다(10 cm 옆에서 0.5 cm). 앞뒤는 화각이 73.7도인 웹캠을 기준으로 하며, 화각이 다르면 그만큼 비율이 틀린다. 웹캠을 켜고 귀를 재면 소리로 이 비율을 바로잡고, 이제 앞뒤에도 함께 적용한다.
- **영점을 거듭 눌러도 기준이 밀리지 않는다**: 지금까지는 영점마다 앞 영점의 자를 이어받아서, 하루 사이에 얼굴 폭의 기준이 상자와 15%까지 벌어졌다. 이제 영점은 늘 상자로 센다. 자세를 바꿔 가며 영점을 열두 번 누르는 시험(그린 머리)에서 어긋남이 가장 컸던 때 6.6%이던 것이 1.2%가 되었다.
- **상자를 더 곱게 잰다**: 윈도우의 얼굴 찾기는 정해진 몇 가지 크기로만 찾아서 상자가 3%까지 크거나 작게 나온다. 그림을 조금씩 크고 작게 보여 주고 평균하면 0.6% 안에서 같은 값이 나온다(2 m, 실제 웹캠).
- **예전 판의 영점은 그대로 쓴다**: 처음 켤 때 폭만 상자 기준으로 바꿔 적는다. 영점도 귀 측정도 다시 할 필요가 없다.
- 4.5 m까지 셈한다(지금까지는 2.8 m).

## 2026-12-24 새로 재면 새 측정만 쓰고, `빠른 정면` 뒤에도 움직임 보정이 남는다
- **`빠른 정면` 뒤에 사라지던 것**: 고개를 돌리거나 몸을 옮겼을 때 쓰는 필터 다섯은 `8자세`로만 잰다. `빠른 정면`으로 다시 재면 이것을 이어 쓰게 되어 있었지만, 같은 배치인지 보는 자가 잘못되어 거의 늘 지워졌다. 7분 사이에 이어서 잰 것도 다른 배치로 보았다.
- **같은 배치인지 보는 자를 바꿨다** (`meas::matchSetups`): 직접음의 봉우리가 옆 봉우리로 바뀌거나(0.25 ms) 몇 cm 옆에 앉아도 알아보게 스피커마다 시각을 따로 맞추고, 40 ms까지의 응답을 250–800 Hz에서 견준다. 실제 녹음 14개에서 같은 배치는 0.85 이상, 스피커를 옮기기 전과는 0.79 이하라 0.82에서 나눈다. 예전 자로는 같은 배치가 0.15–0.94, 다른 배치가 0.75까지여서 나눌 수 없었다.
- **이어 쓰는 필터를 지금에 맞춘다**: 다시 앉으면 두 스피커의 소리가 닿는 차이가 달라진다. 그만큼 필터를 옮기고(`shiftSpeakerLag`, 센터는 그대로), 새 정면 필터와 섞는다(`mixWithNewFront`). 섞는 몫은 그사이 정면이 바뀐 정도와 자세에 따라 다른 정도에서 저절로 정해진다. 몇 분 뒤면 거의 그대로 쓰고, 며칠 뒤면 절반쯤, 서브우퍼 상태가 바뀐 저음은 거의 다 새 정면을 쓴다.
- **얼마나 좋아지나**: 사용자의 실제 녹음에서 플러그인이 만드는 필터를 채점했다. 움직인 다섯 자세의 한쪽 소리 나뉨(250–1000 Hz, 두 귀 평균)이다.

| | 같은 날 저녁 | 다른 날(16쌍) |
|---|---|---|
| 새 정면만(지금까지) | 9.1 dB | 9.4 dB |
| 이어 쓰기 | 15.5 dB | 10.6 dB |
| `8자세`로 모두 다시 재기 | 16.8 dB | 16.7 dB |

- **이전 측정과 합치기는 뺐다**: 정면을 여러 번 잰 것을 한 필터로 합치면(새것까지 5번) 재지 않은 다른 날에는 0.8 dB 깊어졌지만, 잰 날에는 3.8 dB 얕아졌다. 이제 새 측정만 쓴다. 전에 합쳐 둔 파일은 그대로 읽는다.
- `8자세`로 잰 귀 파일의 소리는 그대로다. 다시 잴 필요는 없다.
- 녹음과 계산으로 확인했다. 귀로는 아직 견주지 않았다.

## 2026-12-24 웹캠을 건드려도 영점을 다시 누르지 않는다
- **웹캠이 돌아가거나 기울면 영점이 저절로 따라간다** (`tools/RoomAnchor.h`, `tools/RoomKeeper.h`): 영점은 지금까지 웹캠 그림 속의 한 점이었다. 웹캠이 1도만 돌아가도 2 m 앞의 머리는 3.5 cm 옮겨 앉은 것으로 읽혔고, 영점을 다시 눌러야 했다. 이제 영점을 누를 때 머리 뒤의 방에서 움직이지 않는 무늬(책장 모서리, 액자 같은 것) 수백 개의 자리를 기억해 두고 2초마다 견준다. 웹캠이 돌아갔으면 그만큼 영점과 잰 자리를 옮기고 창에 알린다. PC를 끈 동안 돌아가도 알아본다.
- **재 본 것**: 실제 방에서 25분 동안 웹캠을 가만히 두었을 때 6417번 견주어 흔들림이 95% 0.02 cm 안, 가장 커도 0.06 cm였다. 같은 웹캠의 그림을 메모리 안에서 6도까지 돌려 본 1601번은 모두 알아보았고 95% 0.03 cm 안, 가장 커도 0.09 cm였다(고치지 않으면 1도에 3.5 cm). 손으로 웹캠을 실제로 돌려 본 것은 아직 아니다.
- **그린 방 시험**(답을 아는 가상의 방 400개, 가구 15%와 조명을 바꾸고 6도까지 돌림): 94%에서 답을 내고, 답의 95%가 0.1 cm, 99%가 0.2 cm 안이다. 2000번 가운데 3번은 2–3 cm 틀렸다(그 자리에 있던 큰 책장이 옮겨진 방). 다른 방을 같은 방으로 본 적은 1300번 가운데 없다.
- **낮과 밤**: 웹캠이 가만히 있는 동안 새로 보이는 무늬를 1분에 한 번씩 더 배운다. 그린 방에서 밤에 기억한 방을 낮에 알아보는 비율이 88%에서 97%로 올랐다.
- **웹캠을 다른 곳으로 옮기면** 가까운 것과 먼 것이 서로 다르게 밀려 보인다. 돌림으로 풀리지 않으면 영점이 맞지 않는다고 알리고, 새 영점을 누를 때까지 헤드트래킹을 소리에 쓰지 않는다. 그린 방에서 5 cm 안으로 옮기면 셋에 하나, 10 cm 안이면 절반 남짓, 20 cm 안이면 넷에 셋을 알아챈다. 못 알아채면 돌아간 것으로 보고 고치는데, 10 cm 안이면 영점이 2 cm쯤(95% 5 cm 안) 틀린다. 그러니 웹캠을 다른 곳으로 옮겼으면 영점을 한 번 눌러 주는 것이 맞다.
- **안 되는 곳**: 머리 뒤가 무늬 없는 벽이면 기억할 것이 없어서 예전처럼 동작한다. 웹캠과 스피커가 같은 책상에 있고 책상째 움직이는 방에서는 방이 아니라 책상이 기준이어야 하므로 맞지 않는다.
- 사진은 남기지 않는다. 무늬마다 자리와 모양을 나타내는 숫자만 `LucidField-room.bin`에 적고, 있었던 일은 `LucidField-room-log.txt`에 적는다. 2.5초마다 13 ms(코어 하나의 0.5%)를 쓴다.
- 건드려진 고정 카메라를 배경 무늬로 바로잡는 방법 자체는 감시 카메라 쪽에 이미 있다. 여기서는 그것을 크로스토크 제거의 영점에 썼다. 생각은 2026-12-23에 제미나이가 먼저 적었다.

## 2026-12-24 화면을 새로 그리고 기능을 모두 점검했다
- **화면**: 카드, 상자, 알약 모양 단추, 번호 동그라미를 없애고 여백과 가는 선만 남겼다. 검정과 흰색에 청록 한 가지만 쓰고, 빨강은 손볼 것이 있을 때만 나온다. 왼쪽은 저음, 중음, 중고음이 반대쪽 귀로 새는 양과 그래프, 오른쪽은 `위치`, `신호 모니터`, `카메라`, 아래는 XTC와 헤드트래킹 스위치와 출력이다. 창을 열면 `위치`가 먼저 나오고, 창은 마지막 크기로 열린다. 밝은 화면과 어두운 화면이 있다. 글꼴은 Noto Sans KR에서 쓰는 글자만 뽑아 함께 넣었다(OFL 1.1, `tools/make_ui_fonts.py`).
- **귀 측정**은 할 일을 한 번에 하나씩 큰 글씨로 보여 준다. 고르는 것은 `8자세`, `빠른 정면`, `효과 확인`(예전 이름은 `실측 검증`)이다.
- **웹캠을 위아래로 기울이면 알아본다**: 지금까지는 웹캠이 앞뒤로 옮겨진 것만 알아서, 기울인 뒤에도 예전에 기억한 자리와 견주었다. 이제 머리 높이가 15 cm 넘게 달라 보이면 웹캠이 움직인 것으로 보고, 다음에 누른 영점을 잰 자리로 삼는다.
- **웹캠 그림을 남기지 않는다**: 카메라 화면을 닫은 뒤에도 마지막 그림 한 장이 `C:\ProgramData\LucidField`의 공유 파일에 남아 있었다. 이제 보는 창이 없으면 지운다.
- 그 밖에 고친 것: 헤드트래킹을 끄면 스위치가 잠깐 다시 켜져 보이던 것, 아무 소리도 안 틀었을 뿐인데 "엔진 비활성, 전원 확인"이라고 하던 것, 웹캠을 뽑아도 마지막 그림이 화면에 그대로 남던 것. 영점을 잡으면 잡았다고 알려 준다.
- 소리를 만드는 부분은 그대로다.

## 2026-12-24 책상 자세도 재어 둔다
- **귀를 잴 때 여덟째 자세를 더 잰다**: 책상에서 컴퓨터를 쓸 때 머리는 듣는 자리보다 15–35 cm 앞에 있다. 지금까지는 8 cm 앞까지만 쟀다. 모의 방에서 견주면 한쪽에만 있는 소리의 나뉨(250–1000 Hz)이 자리에서 14 dB, 17–26 cm 앞에서 7 dB, 26–36 cm 앞에서 5 dB다. 책상에서 하듯 앉아 한 번 재어 두면 앞의 두 곳에서 10–11 dB가 남는다. 사용자의 실제 녹음으로는 앞으로 숙인 자세를 다른 날에 재어 두었을 때 9.5 dB, 재지 않았을 때 7.3–7.8 dB다. 재는 시간은 14초 늘어 약 1분 50초다.
- **지금 쓰는 귀 파일은 그대로 쓴다.** 이것 때문에 다시 잴 필요는 없고, 다음에 잴 일이 있을 때 함께 재면 된다. 예전 7구역 녹음도 전처럼 분석된다. 여덟째 자세만 잘못 녹음되면 앞의 일곱 자세를 쓰고 그렇게 알린다. 책상 자세는 다른 자세의 필터를 바꾸지 않는다.
- **재지 않고 셈으로 채우는 방법은 넣지 않았다**: 이미 잰 여섯 자세로 더 앞자리의 소리를 짐작해 채우면 실제 녹음에서 0.7–1.7 dB만 나아졌다.
- **웹캠이 멀어도 가만히 있는 것을 알아본다**: 웹캠을 켜고 재면 목표 자세에서 0.8초 가만히 있을 때 측정음이 나온다. 그런데 2 m 떨어지면 웹캠 값의 잔떨림을 움직임으로 보아서, 절반은 10초를 다 기다린 뒤에야 나왔다. 이제 0.35초 동안 움직인 폭으로 본다. 실제 웹캠 값(앉아서 컴퓨터를 쓰는 60초)으로 견주면 기다리는 시간의 가운데값이 10초에서 1.6초로 줄었다.
- 시험 녹음과 계산으로만 확인했다. 실제 귀로는 아직 재지 않았다.

## 2026-12-24 고개를 돌리면 화살표가 따라온다
- **고개를 돌려도 레이더의 화살표가 따라오지 않거나 반대로 가던 것**: 지금까지는 머리 윤곽의 가운데와 이목구비의 자리를 견주어 각도를 읽었다. 그런데 윤곽은 머리카락, 귀, 의자, 뒤의 벽에 따라 한쪽으로 쏠려서, 가만히 있어도 화살표가 움직이고 돌려도 안 움직이거나 반대로 갔다. 이제 영점 때의 얼굴 그림을 입체 머리에 붙이고, 그 머리를 지금 웹캠 그림과 같아질 때까지 움직인다(`tools/HeadFit.h`). 고개를 돌리면 코가 볼보다 많이 움직이는 것으로 읽으므로 둘레에 무엇이 있든 상관없다. 옆, 앞뒤, 기울임, 숙임도 한꺼번에 나온다.
- 정답을 아는 그린 머리(2 m, 여섯 가지 생김새와 방)로 견준 값: 천천히 30도까지 돌릴 때 각도의 틀림이 4–31도에서 1–6도로 줄었다. 반대쪽을 가리킨 때는 최대 77%에서 0%가 되었다. 얼굴이 아주 넓거나 길면 각도의 크기는 2–5할까지 다를 수 있지만 쪽은 맞는다. 실제 얼굴에는 정답 각도가 없어서 튀는 것만 견주었다(40–55초씩 세 번): 0.1초 사이의 가장 큰 변화가 각도는 11–23도에서 2도 안팎으로, 앞뒤는 3–7 cm에서 1 cm 안으로 줄었다.
- **영점과 전혀 다른 자세에서도 따라간다**: 뒤로 기대어 고개를 든 채 영점을 누르고 책상 쪽으로 숙이면 얼굴이 30도쯤 더 아래를 본다. 그때는 영점 그림이 맞는 데가 없어서 화살표가 0에 멈췄다. 이제 영점 그림이 잘 안 맞으면 지금 얼굴을 그 자리에서 새 기준 그림으로 삼아 이어 따라가고, 자주 돌아오는 자세의 그림은 네 장까지 기억한다. 그 그림을 찍을 때 고개가 어디를 향했는지는 얼굴의 좌우 대칭으로 읽는다: 얼굴 그림을 제 거울상과 맞추면 카메라에 대한 각도의 두 배만큼 돌아가 있다. 이 그림들은 켜 있는 동안만 메모리에 있고 저장하지 않는다.
- **얼굴 찾기가 잠깐 못 봐도 이어진다**: 고개를 크게 돌렸다가 빨리 돌아오거나 손이 입을 가리면 윈도우의 얼굴 찾기가 1초쯤 얼굴을 못 본다. 그동안 화살표가 끝에 걸려 있거나 추적이 끊겼다. 이제 기억한 그림을 마지막 자리 둘레에서 다시 맞춰 본다(그린 머리 열두 번 가운데 여섯 번 0.4–2.2초 끊기던 것이 한 번도 끊기지 않음).
- **영점을 다시 누르지 않아도 된다.** 예전 판이 잡은 영점 그림은 얼굴 가운데가 1–2 cm 비켜 있을 수 있다. 좌우 대칭인 자리를 찾아 저절로 바로잡는다. 고개를 든 채 누른 영점으로 책상 자세에서 좌우 25도를 돌리면 각도가 2–8도 어긋난다(그린 머리 여섯 가지. 이 그림들이 없으면 2–18도이고 둘은 0도에 멈춤).
- **레이더가 실제와 같은 비율로 움직인다**: 가운데의 작은 움직임을 크게 부풀려 그리던 것을 없앴다. 바깥 고리가 25 cm이고, 더 멀리 가면 60 cm로 바뀐다(고리 옆의 작은 글자). 화살표는 방에서 얼굴이 향한 쪽이다.
- **크게 숙여 앞으로 가도 점이 0으로 튀지 않는다**: 영점에서 45 cm 넘게 다르면 웹캠을 옮긴 것으로 보던 규칙이, 앞으로 48 cm 기댄 사람에게도 걸렸다. 이제 자리에서부터 계속 따라간 얼굴은 1분 동안 그대로 믿고, 그 자리에서 새로 찾은 얼굴만 웹캠을 옮긴 것으로 본다.

## 2026-12-24 웹캠이 멀리 있어도 얼굴을 잡는다
- **웹캠을 2 m쯤 떨어뜨리면 얼굴을 찾지 못하던 것**: 지금까지는 카메라 그림을 320×180으로 줄여서 얼굴을 찾고 따라갔다. 2 m에서는 얼굴 폭이 그 그림에서 17점뿐이라 윈도우의 얼굴 찾기(24점부터)가 볼 수 없었다. 이제 카메라를 1920×1080으로 열고(카메라가 되면), 큰 그림에서 얼굴을 찾은 뒤 얼굴 둘레만 확대해 따라간다. 188 cm에서 같은 화면 12장으로 견주면 0장 → 12장이고, 이어서 45초 동안 한 번도 놓치지 않았다. 1920×1080이면 계산으로 4 m쯤까지 찾는다. 가까이 있을 때는 전과 같다.
- **앞뒤 거리를 세 가지로 잰다**: 멀리서는 얼굴 상자 1점이 4 cm라 거칠고, 고개를 숙이면 얼굴 무늬가 작아져 30 cm 뒤로 간 것으로 읽혔다. 이제 얼굴 상자, 얼굴 무늬, 머리 윤곽의 폭 가운데 중간 값을 쓴다(위 항목에서 다시 바뀜: 입체 머리에 붙인 영점 그림으로 재고, 그것이 안 맞을 때만 상자와 윤곽을 쓴다). 188 cm에서 앉아 있는 45초 동안 90%가 1.6 cm 안이었다(무늬만 쓰면 13.9 cm). 좌우는 0.2 cm 안이었다.
- **창의 웹캠 그림이 선명해졌다**: 160×90에서 640×360까지 커졌고, 얼굴이 작으면 그 둘레를 확대해 보여 준다. 흰 십자가 영점이다.
- **웹캠을 옮기면 예전 영점을 쓰지 않는다**: 새로 찾은 얼굴의 크기가 영점 때와 45 cm 넘게 다르면 웹캠을 옮긴 것으로 보고, 소리에 쓰지 않고(헤드트래킹을 끈 것과 같다) `듣는 자리에서 영점을 다시 잡아 주세요`라고 알린다. 새로 잡은 영점이 잰 자리가 된다.
- **영점은 0.5초 동안의 평균으로 잡는다.** 견주는 얼굴 그림도 그동안의 여러 장을 겹쳐 만든다. 어두운 방에서 사진 한 장으로 잡으면 그 한 장의 잡티가 뒤의 모든 값에 남았다. 그린 얼굴, 2 m, 빛을 10분의 1로 줄여 여덟 번씩 견주면 앞뒤가 최대 25 cm 어긋나던 것이 2.7 cm 안으로 들어왔다(빛이 5분의 1이면 0.3 cm 안). 얼굴이 안 보일 때는 영점을 잡지 않고 그렇게 알린다. 예전에는 나중에 얼굴이 처음 보인 순간에 잡혔다.
- **귀 측정을 적용할 때 정면 각도가 0도로 덮이던 것**을 고쳤다. 측정 전 영점을 고개가 조금 돌아간 채 눌렀으면 그 각도만큼 계속 어긋났다.

## 2026-12-24 움직여도 덜 풀리게 (헤드트래킹)
- **잰 자세에 돌아가도 그 자세의 필터가 다 쓰이지 않던 것**: 일곱 자세를 재면 자세마다 필터가 하나씩 생긴다. 지금까지는 필터마다 숫자 하나(옆 cm, 앞 cm, 고개 각도 가운데 하나)만 보고 섞었다. 그러나 옆으로 옮기면 고개도 조금 돌고 몸도 조금 기운다. 그래서 바로 그 자세로 돌아가도 제 필터가 1/4–2/3만 섞였다. 이제 자세의 세 숫자를 모두 써서 가까운 필터일수록 많이 섞는다(`dyn::PoseBlend`). 정면에서는 전과 같이 정면 필터만 나온다.
- **웹캠이 읽는 고개 각도는 웹캠을 기준으로 한 것이다**: 옆으로 옮겨 앉아 화면을 계속 보면 웹캠에는 0도로 보이지만, 방에서는(스피커에게는) 고개가 돌아가 있다. 이제 앉은 자리로 고쳐 읽는다(`dyn::roomYawDeg`).
- **이득**(사용자의 귀 측정 다섯 벌로 계산, 한쪽에만 있는 소리의 두 귀 차이, 250–1000 Hz, 웹캠 오차 포함): 잰 자세에서 고개를 돌렸을 때 11.4 → 14.5 dB, 옆으로 13.0 → 17.6 dB, 앞으로 15.6 → 17.9 dB. 같은 밤에 다시 잰 것으로는 10.5 → 13.2, 12.2 → 15.2, 15.8 → 15.5 dB. 다른 날에는 +0.4–1 dB. **잰 자세와 잰 자세 사이(예: 옆으로 4–10 cm)에서는 0–1 dB뿐이다.** 거기서는 방에서 되돌아오는 소리가 자리마다 달라서, 잰 자세를 어떻게 섞어도 정면(약 17 dB)보다 1–3 dB 낮다.
- **다음에 잴 때는 옆 자세를 더 가까이**(10 cm → 8 cm) 잰다. 사이가 좁아져 옆으로 2.5–10 cm 움직였을 때 0.7–1.6 dB 더 남는다(잰 응답 사이를 채워 넣은 모의 계산). 지금 귀 측정을 다시 할 만한 차이는 아니다.
- 이 방식은 새 판으로 분석한 귀 파일에서 켜진다. 예전 귀 파일은 전과 똑같이 섞는다. 다시 재지 않아도 된다: `[귀 측정]`에서 예전 7구역 녹음을 다시 분석해 적용하면 된다. 거꾸로 새 귀 파일은 예전 판에서 자세 필터가 빠지므로, 예전 판으로 돌아가려면 예전 귀 파일도 함께 되돌린다.
- **드물게 필터가 거의 듣지 않게 만들어지던 결함**을 고쳤다. 한쪽 귀에 닿을 소리가 어느 한 주파수(주로 30 Hz 아래)에서 우연히 사라지면, 필터가 그 한 점만 돌보고 나머지 대역을 거의 돌보지 않았다. 실제 귀 측정 열다섯 벌에서는 일어나지 않았고, 흉내 낸 여든 벌 가운데 아홉 벌에서 일어났다.

## 2026-12-23 켰을 때와 껐을 때의 소리 차이 줄이기
- **벌린 일렉기타가 뭉툭하게 들리던 것**: XTC는 옆 소리(L−R)를 가운데 소리와 같게 만드는데, 가운데 소리는 두 스피커가 서로 지워 1–2 kHz가 파여 있다. 그래서 좌우 끝에 놓인 기타의 0.9–2.2 kHz가 1.3–2.5 dB 줄었다(계산). 1 kHz 위에서 옆 소리의 크기를 끈 상태의 75%까지 되돌린다(`kSideToneMatch`). 위상, 가운데 소리, 800 Hz 아래는 그대로다. 한쪽에만 있는 소리의 1–1.8 kHz 나뉨은 조금 준다.
- **1.25 kHz 위의 옆 소리는 끔과 똑같이 보낸다("고음 그대로", `kSideNaturalHz`)**: 그 위의 XTC는 귀를 막 잰 자리에서만 일했다. 다른 날이나 자리가 조금 다르면 나뉨은 끔과 같고, 짧게 끊어 치는 기타 한 대의 "지지지지"만 10–26%(두 대면 절반쯤) 무뎌졌다(사용자의 귀 측정으로 계산). 이제 0–4%다. 대가는 막 잰 자리에서 1–5 kHz의 나뉨이 줄어드는 것(9.5 dB로 벌린 소리가 5.8 → 4.9 dB). 상수를 0으로 두면 1.25 kHz 위에서도 XTC를 쓰고 크기만 맞춘다. "귀로 영점 맞추기" 소리는 늘 원래 XTC 필터를 지난다.
- **영점에서 옆으로 벗어나 앉으면 가운데 소리도 켬과 끔이 달랐다**: 헤드트래킹은 가까운 스피커 전체를 늦춰 두 스피커의 도착을 맞춘다. 영점에서 옆으로 벗어나 앉으면 이 맞춤이 가운데 소리에도 걸려, 두 스피커가 두 귀에서 같은 1.3–2 kHz를 지운다(끔에서는 두 귀의 구멍이 다른 높이로 갈라진다). 가운데 목소리와 기타의 0.9–2.2 kHz가 옆으로 5–15 cm에서 1.3–3.2 dB, 가장 나쁜 1/3옥타브는 5 dB까지 줄었다(사용자의 귀 측정으로 계산). 이제 1.1 kHz 아래만 맞추고 위는 늦추지 않는다. 차이는 0.1–0.3 dB로 줄고, 1 kHz 아래의 나뉨은 그대로다(`SpeakerWavefrontTracker`의 `alignLowOnly`). **1.7 kHz 위는 머리가 어디에 있든, 웹캠이 무엇을 보든 끔과 같은 소리가 나간다.** 전체 지연은 그대로다.
- **웹캠을 켰을 때만 쓰던 6–9 kHz 확장을 껐다**: 5–8 kHz의 옆 소리를 1–1.6 dB 줄이면서 나뉨은 좋아지지 않았다.
- **웹캠이 가만히 있는 고개를 9–16도 돌린 것으로 보던 문제**를 고쳤다. 다시 측정하거나 영점을 다시 잡지 않아도 된다. 또 웹캠이 틀리더라도 덜 흔들리게, 필터는 고개 각도를 3도까지만 따라간다(2도까지는 무시). 진짜로 10–13도 돌렸을 때의 이득은 절반 넘게 남고, 틀리게 읽었을 때의 손해는 1/4로 준다(사용자의 귀 측정으로 계산, `usableYawDeg`). (2026-12-24: 새 판으로 분석한 귀 파일에서는 끝까지 따라간다. 맨 위 항목 참고.)
- **정면을 보는데 고개가 30도까지 돌아간 것으로 나오던 것**: 윈도우의 얼굴 찾기는 얼굴 상자를 두 모양(높은 것, 낮은 것)으로 주는데, 영점 그림을 상자의 높이에 맞춰 늘여 견주고 있었다. 이제 영점 그림을 얼굴 위에 직접 맞춘다(자리, 크기, 기울기, 세로/가로 비율). 같은 화면에서 12도 → 2도로 줄었다. 필터는 고개를 3도까지만 따라가므로 귀로 들릴 차이는 작고, 화면의 숫자가 맞게 나온다.
- **어두운 방에서도 얼굴을 찾는다**: 빛이 20분의 1로 줄면 얼굴을 찾은 비율이 0%였는데 98%가 되었다(실제 화면을 어둡게 만들어 잰 값, 진짜 어두운 방에서는 아직 확인하지 못했다). 밝은 방에서는 전과 같다. 렌즈 덮개가 닫혀 있으면 `렌즈 덮개를 확인해 주세요`라고 알린다.
- **웹캠이 "귀를 잰 자리"를 기억한다**: 영점은 "머리가 잰 자리에 있다"는 뜻이라, 다른 자리에서 누르면 그만큼 덜 나뉜다. 예전 판은 5–8 cm만 벗어나도 1 kHz 위가 끈 것만 못했다. 이 판은 위를 건드리지 않아 덜 다친다: 옆으로 5 cm 틀리면 280–1000 Hz의 한쪽 소리 나뉨이 막 잰 날 15.8 → 11.3 dB, 다른 날 10.6 → 9.2 dB이고 가운데 음색은 그대로다(계산). 잰 자리에서 옆으로 4 cm, 앞뒤로 8 cm 넘게 벗어난 영점은 화면에 알리고 `[잰 자리로 되돌리기]`로 바로잡는다. 웹캠을 옮겼으면 잰 자리에 앉아 `[여기가 잰 자리]`를 누른다. 귀 측정 뒤 처음 누른 영점이 잰 자리가 된다(`LucidField-seat-zero.txt`, 귀 파일마다 따로).
- **영점은 누르고 3초 뒤의 자세로 잡는다**: 예전에는 누르는 순간의 자세로 잡았다. 그때는 이 창을 보며 마우스를 잡고 있어서, 실제로 영점이 듣는 자세에서 옆으로 4 cm, 고개 26도 넘게 벗어나 잡혔다(12월 23일 웹캠 기록). 그러면 한쪽 소리의 280–1000 Hz 나뉨이 막 잰 날 15.8 → 13.0 dB, 다른 때 10.6 → 10.0 dB로 줄고 가운데 소리가 옆으로 45–65 µs 끌린다(계산). 이제 단추에 `정면을 봐 주세요 3·2·1`이 나온다. 세는 동안 다시 누르면 취소된다. 되돌리기는 바로 된다.
- **앉은 높이를 보여 준다**: 헤드트래킹 화면의 `위아래`는 영점보다 얼마나 높이 앉았는지다. 보여 주기만 하고 소리는 바꾸지 않는다. 높이가 4 cm 다르면 한쪽 소리의 나뉨이 2–5 dB 준다(모의 방 계산).
- 귀 측정 뒤 **미리듣기**가 소리 엔진에 닿지 않던 경로 문제를 고쳤다.

## 2026-12-21 `LucidField` 아키텍처 정리: 100% 순수 LTI + 센터 순수 지연(`LF03`) & 120 Hz 트래킹 고역 확장
기존 `ClearXTC`에서 **`LucidField`** 로 이름을 정리하고(기존 `ClearXTC-my-ears.xtch`, 테마·헤드트래킹 설정, 측정 기록 폴더는 재측정 없이 자동 승계), 시변 비선형 분리기(`CVF-XTC`·`>2.2 kHz` 디퓨즈 회전기)와 센터 구속을 푼 자유 2×2 역필터(`PM-XTC`)를 실측 귀 홀드아웃·혼합음원 검증으로 모두 기각한 뒤, **100% 순수 선형(LTI)과 센터(`L=R`) `0.000 dB` 순수 지연을 동시에 지키는 `LF03` 코어**로 확정했습니다.

1. **센터(`L=R`) `0.000 dB` 순수 지연 & 100% 순수 선형(LTI) 신호 경로 (`Source/PluginProcessor.cpp`, `Source/DynamicConvolver.h`)**:
   - 스피커 출력을 $S_L = M(t-D) + h_L * S$, $S_R = M(t-D) - h_R * S$ ($M=\frac{L+R}{2}$, $S=\frac{L-R}{2}$)로 합성합니다.
   - 센터 보컬·말소리·모노 킥은 스피커에서 **아무 EQ 없는 순수 지연(`0.000 dB`, `< 1e-6`)** 으로 나가므로 Dirac ART 저역 보정과 충돌하지 않습니다. (2026-12-23에 바로잡음: 헤드트래킹을 켜고 영점에서 옆으로 벗어나 앉으면 스피커 맞춤 때문에 귀에서는 센터 음색이 끔과 달랐습니다. 맨 위 12월 23일 항목 참고.)
   - 비선형 음원 분리기·STFT 마스크·디퓨즈 슈뢰더 올패스를 모두 제거해 `-0.46 dBFS` 아래에서 **중첩 원리 오차 `< 1e-6`**, **고조파·상호변조 왜곡 `0.000%`**, **팝 코러스·재즈 혼합곡 분리도 유지**를 보장합니다(총 지연 `9.50 ms` 유지).
2. **85 ms 3대역 방 반사·정재파 제어 (`Source/XtcDesign.h`, `LF03`)**:
   - 실측 귀·방 응답(최대 `85 ms`, `4096`탭 @ 48 kHz)의 중첩 정면 회차를 합산해 `125–400 Hz` ±12 dB / `>= 600 Hz` ±6 dB 평탄 스피커 엔벨로프 한도 안에서 좌·우 비대칭 귀 응답을 함께 최적화합니다.
3. **120 Hz 광학 헤드트래킹 & 32탭 카이저-싱크 파면 정렬** (여기 적힌 `6.0–9.0 kHz` 확장은 2026-12-23에 껐다):
   - 트래킹이 꺼져 있을 때는 정적 `LF03` 필터(`3.5–6.0 kHz` 페이드)와 비트 단위로 동일하게 동작하며, `LucidFieldTracker.exe`가 얼굴을 잠그면 32탭 카이저-싱크 분수 지연(`±0.006 dB` @ 20 Hz–16 kHz)으로 두 스피커 파면 도달 시간을 실시간 고정하고 24 ms 크로스페이드로 **`6.0–9.0 kHz` 확장 핀나 상쇄(`0.000 dB` 센터 순수 지연 유지)** 로 매끄럽게 전환합니다.
4. **헤드트래킹 · 귀 측정 원스톱 통합 마법사 & 실시간 활성 실측 검증 (`Source/MeasurePanel.cpp`, `Source/MeasureAudio.cpp`, `Source/Measure.h`, `Source/ClosedLoop.h`)**:
   - `귀 측정` 한 화면에서 웹캠 미리보기, 목표 자세, 8자세 측정을 함께 진행합니다. 웹캠이 얼굴을 보면 각 목표 자세에 머리를 맞추고 0.8초 정지하면 측정음이 자동 발사되며(웹캠 미연결 시 기존 타이머 자동 폴백), 외장 녹음기 WAV와 USB 직결 모두 자세 세션(`LucidField-measure-poses.txt`)을 자동 매칭해 **정면 영점 평균·좌우반전 자동 수정·음속 거리 배율 교정·웹캠 좌표 기반 `XTPM` 앵커**를 계산하고 원클릭 적용 시 트래킹까지 한 번에 활성화합니다.
   - `효과 확인`은 XTC와 헤드트래킹을 켜 둔 채로 정면·오프센터 임의 자세의 실제 고막 분리도(`0–100 ms` / `0–6 ms` 6대역 dB)를 기존 귀 필터 변경 없이 읽기 전용으로 검증합니다.
   - 참고: 개인 연구용 공개 프로젝트이며 별도 특허 법률 검토는 수행하지 않았습니다. 소스코드의 라이선스는 `MIT`입니다.

---

## 이전 개발 기록 (ClearXTC v1~v4)

**2026-12-18부터 필터는 모두 내 귀 측정값으로만 만듭니다.** 머리 모델(블렌드, SADIE 원래 크기, 대형 머리 모델)과 BACCH 방식 선택지는 제거했습니다. 내 귀 측정 파일이 없으면 XTC가 꺼지고 소리는 지연만 됩니다(아래 "메뉴 정리"). 머리 모델에 대한 설명은 기록으로 남겨 둡니다.

## 동작 원리
1. **센터(L+R)는 전혀 처리하지 않습니다.** 지연만 걸리므로 보컬, 베이스 등은 바이패스와 같습니다.
   "음색 변화 없음"은 센터에 대한 말입니다. 넓게 퍼진 소리와 잔향은 XTC를 켜면 귀에서 저음이 늘고 1–2.5 kHz가 줄어 조금 어둡게 들립니다. 필터 탓이 아니라 XTC 원리에서 오는 변화입니다(아래 "음색 보정").
2. **사이드(L−R)만** 처리합니다. 좌우로 패닝된 소리가 센터 소리와 같은 응답으로 같은 쪽 귀에 도달하도록 맞추면, 반대쪽 귀로 새는 성분이 상쇄됩니다.
3. 사이드 필터는 **실측 머리 57개(아래 참고)를 동시에 고려한 minimax(Lawson) 설계**였습니다. 가장 안 맞는 머리를 기준으로 최적화합니다. 지금은 내 귀 측정 위치 5곳에 맞춘 가중 최소제곱만 씁니다(아래 "내 귀 측정").
4. **상쇄 대역 200 Hz–3.5 kHz, 3.5–6 kHz에서 서서히 빠지고, 6 kHz 이상은 정확히 바이패스**입니다.
   19명 분석 결과, 5 kHz 이상에서는 자연적인 머리 그림자만으로도 이미 −13~−15 dB였습니다. 그 대역에 XTC를 걸면 일부 머리에서 오히려 나빠졌습니다.
5. **평탄한 스피커 출력 엔벨로프 제한**(Choueiri, J. Audio Eng. Soc. 문헌 참고)을 씁니다. 스피커로 나가는 신호의 엔벨로프 max(|H_s|, |H_d|)가 **+3 dB를 넘지 않게** 제한합니다.
   BACCH에 따르면 XTC 착색의 원인은 이 엔벨로프의 봉우리입니다. 봉우리가 방 울림, 스윗스팟 밖에서 듣는 소리, 다이내믹 레인지에 영향을 줍니다.
   상한을 12 dB에서 3 dB로 낮춰도 500 Hz–3 kHz의 상쇄 성능은 그대로이고, 400 Hz 아래 대역만 상쇄 깊이를 일부 내줍니다.
   상한보다 1.5 dB 아래까지는 필터를 정확히 그대로 두고, 그 위에서만 3 dB 폭의 부드러운 knee로 꺾습니다.
   봉우리 상한은 **+3 dB**입니다(+6 dB도 시험했지만 넓은 저역 부스트 때문에 되돌렸습니다). 이 상한은 사이드 채널의 400 Hz 아래에서만 걸립니다.
   **골짜기에도 하한을 둡니다(−3 dB).** 그래서 사이드 채널 이득은 **±3 dB 안**에만 머뭅니다.
   (−6 dB까지 푸는 "골짜기 한도" 조절기를 잠시 넣었다가 제거했습니다. −6 dB면 1.6–2.5 kHz 상쇄가 3.5–5 dB 깊어지지만 그 대역의 사이드 소리가 스피커에서 최대 6 dB 줄어듭니다. `tools/tuning_study --bands`)
   이전에는 1.6–1.9 kHz에 −12 dB 골짜기가 있었고, 넓게 퍼진 스테레오 소스에서 음색 변화로 들릴 수 있었습니다.
   이 처리의 대가는 상쇄 성능 중앙값 약 0.5 dB입니다. 대신 최악 머리 기준 크로스토크는 −7.3 dB에서 −11.3 dB로 좋아졌습니다.
   다중 머리 필터는 1/6옥타브로 스무딩한 뒤 엔벨로프를 다시 적용합니다. 그래야 짧은 지연(8 ms, 2026-12-17까지 4 ms)으로도 정확히 구현됩니다.
   위상은 단위 벡터의 평균 방향으로 스무딩합니다. 1024탭으로 자른 뒤 엔벨로프를 0.25 dB 넘으면, 한도 안으로 자르고 다시 1024탭으로 자르는 과정을 넘지 않을 때까지 반복합니다(최대 12번). 기본 머리 모델은 이미 한도 안이라 바뀌지 않습니다.
   (2026-12-17 수정: 처음 실제로 잰 내 귀 측정에서는 위치 5곳이 서로 많이 달라, 펼친 위상의 평균이 2π씩 엉뚱하게 튀었습니다. 그래서 사이드 필터 1.3 kHz에 −24 dB 골짜기가 생겼고 그 부근 크로스토크가 XTC를 끈 것보다 나빴습니다. 270 Hz에서도 +4.7 dB로 한도를 넘었습니다.)
   **CPU 최적화**: 사이드 필터는 1024탭(48 kHz)입니다. `tools/tuning_study`로 시험했을 때 4096·2048·1024·512탭이 처음 보는 귀에서 같은 점수를 냈습니다.
   센터는 순수 지연이라 컨볼루션 대신 지연선으로 처리하고, 사이드만 컨볼루션을 합니다(왼쪽·오른쪽 스피커 필터, 2채널 한 번). 리미터는 실제로 제한할 때만 미리보기 구간을 훑습니다.
   `tools/cpu_bench` 측정 결과, 처리 비용이 CPU 한 코어의 1.32%에서 0.65%로 줄었습니다(약 2배). 실제 출력 검사 결과도 이전과 똑같습니다.
   출력 끝에 **룩어헤드 리미터(−0.3 dBFS, 1.5 ms)** 가 있고, 한계 아래에서는 비트 단위로 투명합니다. 넘칠 때는 전체를 1 dB까지만 낮추고, 더 넘치는 만큼은 XTC가 더한 저음에서 덜어 냅니다.
6. 총 지연은 **9.5 ms**(XTC 8 ms + 리미터 1.5 ms)이고, DAW에 보고되어 자동 보상됩니다. 2026-12-17까지는 5.5 ms(XTC 4 ms)였습니다. 늘린 까닭은 아래 "각도 설정 삭제와 8 ms 지연"에 있습니다.

## 머리 모델 (2026-12-18 플러그인에서 삭제, 기록)
플러그인에는 더 이상 없습니다. SADIE II 데이터(`data/sadie_hrir.xtch`)는 플러그인에 넣지 않고, 테스트와 도구(측정 자체 검사, 설계 검사)에만 씁니다.
- **기본값이던 "Robust blend"**: SADIE II 실측 HRTF 19세트(사람 18명 + KEMAR)를 사용합니다. 각 세트마다 세 가지 버전을 만듭니다.
  - 원래 크기
  - 큰 동아시아인 머리(9.56 cm) 크기로 주파수 스케일링(Middlebrooks 1999)
  - 한국인 평균 머리(9.25 cm) 크기로 스케일링
  - 각 피험자의 머리 크기는 측정된 ITD에서 추정했습니다(7.8–10.2 cm).
  - 측정 데이터는 1/6옥타브로 스무딩해 사용합니다.
- 메뉴에서 고를 수 있는 다른 모델: "실측 머리 원래 크기만"
- **"대형 동아시아인 머리 모델"**: 큰 머리 둘레(ITD 반지름 약 10.2 cm) 기준으로 실측 19세트를 모두 그 크기(±3%)로 맞춰 minimax로 설계합니다.
  둘레 → 반지름은 한국인 평균 머리(57 cm → 9.25 cm)를 비례 확대한 뒤 Algazi 식으로 구합니다(65 cm면 10.1 cm).
  (둘레를 직접 넣는 슬라이더는 생략하고 고정값으로 시험했습니다.)
  `tools/head_size_study`로 시뮬레이션한 결과(27.4°, 듣는 사람 10.1 cm)입니다.
  - 가장 안 맞는 귀 모양 기준 크로스토크: 기본 블렌드 −8.7 dB → 맞춤 −10.8 dB
  - 중앙값: 비슷함(−16.7 / −16.0 dB)
- **동아시아인 검증**: 공개된 한국인 실측 HRTF는 없어서, 일본 도호쿠대 RIEC 데이터(103명)로 확인했습니다.
  이 데이터는 라이선스상 공개할 수 없어서 저장소에는 넣지 않았습니다.
  - 지금 필터(SADIE II로만 설계)를 처음 보는 일본인 귀(대형 머리 반지름 기준으로 스케일링)에 적용한 결과: 중앙값 −13.1 dB, 최악 −9.1 dB (유럽인 −16.0 / −10.8 dB)
  - 일본인 데이터 절반을 설계에 넣으면 나머지 일본인(−10.4 / −4.9 dB)과 유럽인 모두 오히려 나빠져서 넣지 않았습니다(`head_size_study --combine`).
  - RIEC 데이터는 300 Hz 아래가 물리적으로 맞지 않고, 좌우 음량 차이가 SADIE보다 전 대역에서 2–4 dB 작습니다. 측정 장비 차이가 섞여 있다는 뜻입니다.
- 구형(sphere) 모델은 메뉴에서 뺐습니다. 실측 머리보다 부정확하고, 실측 데이터가 항상 들어 있어 예비용도 필요 없기 때문입니다.
  코드에는 테스트용과 머리 크기 스케일링 기준(Algazi 반지름)으로만 남아 있습니다.
  정확한 강체 구 모델(Rayleigh 급수, Duda & Martens 1998)로 교체해 두었습니다.
- 머리 움직임에 강하게 하는 다중 "각도 제어점" 기법도 시험용으로 두었지만 기본값은 끕니다.
  시뮬레이션에서 각도 오차가 0, ±3, ±6, ±9°인 모든 경우에 이득이 없었고, 각도가 정확할 때는 1.5–4 dB 손해였습니다.

## 테스트 결과 (실제 FIR, 48 kHz, 블렌드 필터를 57개 머리 각각에 적용)
| 주파수 | 최악 머리 | 중앙값 | 일반 스테레오(중앙값) |
|---|---|---|---|
| 200 Hz | −5.4 dB | −6.8 dB | −1 dB |
| 317 Hz | — | −14.3 dB | −2.3 dB |
| 500 Hz–1 kHz | −16 ~ −17 dB | −22 ~ −27 dB | −4 ~ −8 dB |
| 1.3–3.2 kHz | −7.5 ~ −13.6 dB | −12 ~ −20 dB | −6 ~ −9 dB |
| 6 kHz 이상 | 바이패스와 동일 | | |

- 스피커 엔벨로프 최대값: +3.1 dB(이전 버전은 +12.2 dB)

- 센터 경로: 순수 지연(오차 0)
- 리미터: 한계 아래 오차 0, +12 dBFS 입력 시 출력 −0.30 dBFS, XTC가 더한 저음 때문에 넘칠 때 전체는 1 dB까지만 낮아짐
- 최악 머리·최악 주파수 기준 크로스토크: −7.3 dB (1.6 kHz 부근)

## 파라미터
화면: 위는 프로필 메뉴, `입체 체감음`, `귀 측정`, 밝은 화면과 어두운 화면을 바꾸는 단추, 왼쪽은 `분리도`(상단 3대역 수치 + 실시간 음장 HUD)·`필터`·`방 진단`, 오른쪽은 `위치`·`카메라`, 아래는 XTC와 헤드트래킹 스위치, 출력입니다.

패널의 출력은 돌리는 노브가 아니라 숫자 칸입니다.
- 숫자를 누르고 새 값을 입력한 뒤 Enter를 누르면 됩니다(쉼표도 됨, 범위를 넘으면 끝값으로 맞춤).
- 양옆의 − / + 버튼은 한 번 누를 때마다 0.5 dB씩 바꾸고, 누르고 있으면 계속 바뀝니다.
- 숫자 칸 위에서 마우스 휠을 돌려도 같은 단위로 바뀝니다.

- 스피커 배치(각도·거리): 귀 측정(`8자세`·`빠른 정면`)의 음속 ITD와 다점 이동 기하에서 **스피커 반각을 자동 인식**해 프로필별로 저장하며 별도 수동 입력이 필요 없습니다(`위치` 탭의 스피커 그림에 마우스를 올리면 각도를 알려 줍니다). 거리는 어림값이라 안에서만 쓰고 숫자로 적지 않습니다. DAW 호스트 파라미터(`APVTS`)는 `Output` 1개만 유지하며, 예전 저장 상태의 각도 파라미터는 읽을 때 무시합니다.
  아래는 각도 설정이 있던 때의 참고입니다. 한쪽 각도 = asin((스피커 사이 거리 / 2) / 스피커까지 거리)이고, 거리는 앉은 자세에서 정수리 가운데부터 고음 콘 가운데까지 잽니다.
  `tools/tuning_study --angle` 결과(대형 머리 반지름 기준으로 스케일링한 18명, 처음 보는 귀, 1–3.5 kHz 중앙값)입니다.
  - 정확할 때 −12.2 dB, ±3° 틀리면 최대 2.5 dB, ±6° 틀리면 최대 4.6 dB를 잃습니다.
  - "아주 큰 머리" 모델이 각도가 넓게 틀렸을 때 조금 더 버팁니다(+3°에서 −11.5 dB, 블렌드는 −9.7 dB).
- 듣는 거리는 설정이 필요 없습니다(`tools/tuning_study --distance`, 강체 구 모델).
  측정 거리(1.2 m)와 달리 0.5 m에 앉아도 차이는 최대 2 dB이고, 그마저 이미 −20 dB 이상 지워지는 곳에서만 생깁니다.
  실제로는 사람마다 다른 귀 모양 때문에 −10~−16 dB에서 막히므로 거리 차이는 묻힙니다.
- 필터 엔진 (**`실측 방 반사 상쇄`**, 단일 최적 엔진): 하위 3개 필터(`자연 ±3 dB`, `균형 ±6 dB`, `근접 + 저음`)와 `Ear Filter`(`ears`) 선택 매개변수를 없애고, 내 귀 인이어 측정값으로만 만드는 단일 최적 엔진 **`실측 방 반사 상쇄`**(좌·우 2×2 결합 역산 + 85–171 ms 3대역 시간-주파수 방 반사·정재파 제어 + ADMM, 8192탭(171 ms) 저역 룸모드 꼬리, 사이드 한도 `+6/−9 dB` / 100–300 Hz 저음 `±12 dB`, `LF06` 캐시)만 항상 작동합니다. 센터(L+R)는 전 대역 0 dB 순수 지연으로 통과합니다. 측정 파일이 없으면 XTC 없이 순수 지연만 통과하며, 예전 저장 상태(`ears`, `head`, `angle` 등)를 읽을 때는 삭제된 항목을 자동으로 버리고 `Output`(출력 음량)만 그대로 유지합니다.
- 실시간 음장 HUD 및 체감 도구: Equalizer APO-XT에서는 패널(`Editor.exe`, 또는 격리 호스트 `EqualizerAPOHost.exe --edit-pipe`)과 실제 소리를 내는 엔진(`audiodg.exe`, `LOCAL SERVICE`)이 분리되어 있으며, `Editor.exe`는 열린 VST 패널에 루프백 미리듣기 스트림(`PanelFeedEngine`)을 주입하고 무음 입력 시 플러그인 잔향 꼬리가 나오면 스피커로 다시 재생(`Panel monitor`)하는 특성이 있습니다. LucidField는 패널이 열려 있을 때 `PanelFeedEngine` 미리듣기 출력을 무음으로 격리해 에코·피드백 루프를 원천 차단하고, `C:\ProgramData\LucidField\LucidField-live-v4.bin` 공유 메모리 브리지(`Source/EngineBridge.h`)를 통해 실제 `audiodg.exe`의 측정 파일 로드 여부, 전원 켜짐 여부(`kFlagEngineNotRunning`), 3대역 실시간 음상 레이더·대역별 폭/상관도·리미터 보호량을 `분리도` 화면에 직결 표시합니다. 위의 `입체 체감음`으로 부드러운 광대역 핑크 노이즈 좌/가운데/우 및 360° 입체 회전음을 재생하며 공간 확장을 비교할 수 있고, 디지털 루프백 검증은 CLI 도구 `loopback_check.exe`로 수행합니다. 측정 파일 교체 시에는 상위 `config` 폴더의 `LOCAL SERVICE` 읽기 권한 상속을 자동으로 보장합니다(`ensureParentAclInheritance`).
- Output: 출력
- XTC 비교 (같은 음량): 화면 아래의 `XTC` 스위치로 XTC만 끄고 켜며 비교합니다. 끈 동안에도 출력(Output) 이득은 그대로 걸리고 지연도 같아서, 바뀌는 것은 XTC뿐입니다(가운데 소리는 켜고 꺼도 음량까지 완전히 같음, 20 ms 크로스페이드). 끈 쪽도 XTC 쪽과 같은 리미터(−0.3 dB)를 거칩니다. 패널이 `C:\ProgramData\LucidField`에 `LucidField-compare-off.flag`(만료 시각)를 두면, 실제 소리를 내는 오디오 엔진의 LucidField도 0.1초 안에 따라 끕니다. 엔진이 따라 끄면 `분리도`·`위치` 화면에 "XTC 꺼짐" 상태가 반영됩니다. 패널을 닫으면 XTC가 다시 켜지고, 패널이 갑자기 꺼져도 8초 안에 저절로 켜집니다. 측정 중에는 측정이 우선입니다(이득 1).
  - 처음 판(3447752)은 이 파일을 EQ APO 설정 폴더에 두고 2초마다 갱신했는데, 끈 동안 2초마다 "틱" 소리가 났습니다. EQ APO는 설정 폴더(하위 폴더 포함)의 파일이 하나라도 바뀌면 설정을 통째로 다시 읽고 플러그인을 새로 만듭니다. 그래서 실행 중에 바뀌는 신호·브리지 파일은 설정 폴더 밖 `C:\ProgramData\LucidField`에 둡니다(`ClearXtcProcessor::getSignalFolder`). 또 새로 만들어진 엔진이 첫 블록부터 비교·측정 상태를 따르게 했습니다.
- 화면 탭: `분리도`는 상단 3대역(`저음 125–400`, `중음 400–1.6k`, `중고음 1.6–3.5k`) 크로스토크 상쇄 수치(실측 효과 확인 값 우선, 미실측 시 설계 예측)와 하단 실시간 3대역 음장 HUD·음상 레이더를 함께 보여 줍니다. `필터`는 옆 소리에 거는 왼쪽과 오른쪽 필터 곡선이며, 마우스를 올리면 그 주파수의 값이 나옵니다. `방 진단`은 초기 반사 ETC·가상 개선 시뮬레이션과 읽기 전용 450 ms 가변 창 `룸 커브`를 제공하며, `비교`로 방을 바꾸기 전과 뒤를 겹쳐 보고 `저장`에서 기준 저장·요약 복사·REW 파일 내보내기를 고릅니다.
- 예전에 있던 Spread(악기 위치를 바깥으로 펼치는 기능)와 저지연 모드는 원본 믹스를 바꾸지 않기 위해 뺐습니다. 지연은 9.5 ms입니다.

## 내 귀 측정 (귀 마이크)
귀 입구에 끼우는 측정용 마이크(EarEqual BCR 등, 좌·우 독립 `.cal` 캘리브레이션 파일 선택 지원)와 스테레오 녹음기(Zoom H1essential)로, 내 스피커에서 내 귀까지의 소리를 직접 재서 "내 귀 측정값" 머리 모델을 만듭니다.

**측정 순서**: 전부 LucidField 창 안에서 합니다. 오른쪽 위의 `귀 측정`을 누르면 측정 화면이 열립니다.
1. 준비: 귀 마이크를 양쪽 귀에 끼우고(L이 왼쪽 귀) 녹음기 MIC/LINE IN에 꽂고, 녹음기 메뉴에서 플러그인 파워를 켭니다. 음악은 멈추고, 스피커 소리 크기는 평소대로 둡니다.
2. **`시작`**: 녹음기를 USB로 연결해 두었으면 1차 측정과 2차 마무리 정밀 보정을 원스톱으로 재생·녹음합니다. 연결하지 않았으면 대기 카운트다운 뒤에 시작하니, 그 사이에 녹음기 녹음을 켜고 평소 자리에 앉습니다. 할 일은 화면의 큰 글씨와 한국어 목소리(Windows 음성)로 안내합니다. 다 됐다는 말이 나오면 녹음을 멈춥니다.
3. **`녹음 파일 열기`**(따로 녹음했을 때만): 녹음기를 USB로 연결하고 누르면 파일 고르는 창이 녹음기의 가장 최근 녹음을 먼저 보여 줍니다. 10초쯤 뒤에 "잘 쟀어요" 또는 "다시 재는 게 좋아요"가 나옵니다.
4. **`이 측정값 쓰기`**: 이 측정값을 쓰는 파일 자리에 넣습니다. 소리 엔진이 새 파일을 스스로 다시 읽으므로 다른 조작은 필요 없습니다.
   분석만 해서는 지금 쓰는 측정값이 바뀌지 않습니다. 잘못 잰 새 측정이 좋은 측정값을 몰래 덮어쓰지 않게 하려는 것입니다. 바뀌기 전 측정값은 기록 폴더에 `이전 측정값.xtch`로 남습니다. `빠른 정면`으로 쟀으면 움직였을 때의 필터는 전에 잰 것을 이어 씁니다(스피커 배치가 같을 때).
- USB로 연결한 녹음기는 이름에 "H1"이나 "ZOOM"이 들어간 입력 장치로 알아봅니다. 연결해 두고도 따로 녹음하려면 `따로 녹음해서 재기`를 누릅니다. `멈추기`로 언제든 멈춥니다.
- 측정음은 왼쪽 스피커, 오른쪽 스피커 순서로 나오고 자세마다 반복합니다(`정밀 측정`은 USB 약 3분 10초·따로 녹음 약 2분 40초, `빠른 정면`은 약 40초). USB로 재면 자세마다 바로 확인해서, 소리가 끊긴 자세만 다시 잽니다. 측정음은 config.txt에서 LucidField가 걸린 기본 출력 장치로 나갑니다.
- **측정하는 동안 LucidField가 저절로 꺼집니다**: 패널이 `C:\ProgramData\LucidField`에 `LucidField-measuring.flag`(만료 시각)를 두고 1초마다 갱신하면, 모든 LucidField가 소리를 처리하지 않고 그대로 내보냅니다(20 ms 크로스페이드, 지연은 그대로). 측정이 끝나거나 멈추면 파일을 지우고, 패널이 갑자기 닫혀도 6초 안에 만료돼 XTC가 돌아옵니다. config.txt는 건드리지 않으므로 Equalizer APO 편집기를 열어 둔 채로 측정해도 됩니다.
  이 파일과 내 귀 측정 파일은 이름 바꾸기 한 번으로 교체합니다. JUCE의 파일 교체(ReplaceFile)는 교체하는 순간 파일이 잠깐 없어 보여서, 측정 도중 ClearXTC가 잠깐 다시 켜질 수 있었습니다(2026-12-06 수정, 시험에서는 읽기 7번 중 1번꼴로 잘못 읽음).
- 한쪽 마이크가 안 들어왔거나, 모노이거나, 무음이거나, 너무 짧은 녹음은 결과를 만들지 않고 이유를 알려 줍니다.
- 녹음, 결과, 분석 내용은 `문서\ClearXTC 측정 기록\<날짜-시간>`에 남고, 그 전 측정값도 `이전 측정값.xtch`로 남습니다.
- 측정 파일은 Equalizer APO 설정 폴더의 `ClearXTC-my-ears.xtch`입니다(파일이 없으면 XTC가 꺼지고 소리는 지연만 됩니다. 2026-12-18 전에는 기본 블렌드를 썼음). 실제 스피커 위치가 측정에 들어 있습니다(그래서 각도 설정을 없앴습니다).
- 명령줄로도 할 수 있습니다: `xtc_measure play --voice --wait 20 --out "Speakers"`, `xtc_measure analyze <녹음.wav> --file <결과.xtch>` (이때는 ClearXTC를 직접 꺼야 함).

**계산 방식** (`Source/Measure.h`, 재생·녹음·목소리는 `Source/MeasureAudio.cpp`, 화면은 `Source/MeasurePanel.cpp`)
- 측정음은 20 Hz–20 kHz 지수 스윕입니다. 녹음 전체에서 스윕 10개(위치 5곳 × 스피커 2개)를 정해진 간격으로 찾아내므로 녹음기와 PC의 시계가 달라도 됩니다.
- 스윕마다 양쪽 귀의 임펄스 응답을 구하고, 가까운 귀의 직접음 2.5 ms 앞부터 6 ms 뒤까지를 남깁니다(벽 반사는 빼고 책상 같은 가까운 반사는 포함).
- 왼쪽 스피커와 오른쪽 스피커 측정을 기하평균으로 합칩니다. 그러면 왼쪽·오른쪽 마이크의 감도 차이가 정확히 지워집니다.
- 머리 위치 5곳에 가중 최소제곱으로 맞춘 필터를 만듭니다. 가중치는 정면(1, 5번) 2, 몸 앞으로(4번) 1, 고개 돌림(2, 3번) 0.5입니다(`kOwnEarsFitIterations`, `ownEarPositionWeight`). XTC 대역은 다른 머리 모델과 같습니다(3.5–6 kHz에서 서서히 끔).
  - 2026-12-17까지는 가장 나쁜 위치에 맞추는 minimax였습니다. 그러면 일부러 고개를 돌린 위치가 필터를 정해서, 정면에서 1–2.5 kHz가 대형 머리 모델보다 나빴습니다(아래 표).
  - 2026-12-11까지는 8 kHz까지 넓혔습니다(5–8 kHz에서 끔). 사람 121명(SADIE, RIEC)이 각자 자기 귀로 설계했다고 놓고 실제 왼쪽·오른쪽 귀 응답으로 따져 보니, 3.5 kHz 위에서 이득이 없고 조금 나빴습니다(3.5–8 kHz: RIEC −4.3 대 −5.2 dB, SADIE −9.2 대 −9.5 dB). 이 대역에서는 두 귀가 서로 달라서, 좌우 대칭을 가정하는 지금 구조로는 자기 귀로도 지우지 못합니다. 그런데도 옆 소리 음색은 8 kHz까지 바뀌므로 되돌렸습니다.

**자체 검사** (`xtc_measure selftest data\sadie_hrir.xtch`): SADIE II 사람 귀로 가짜 녹음을 만들어 분석합니다(책상 반사, 잡음 −75 dBFS, 마이크 감도 차이 1 dB, 녹음기 시계 40 ppm 차이, 위치 사이 머리 1° 움직임, 측정 전 마이크 부딪힘·발소리, 목소리 안내, 쉬는 동안 기침 포함). 같은 녹음을 녹음기 44.1 kHz 설정으로 바꿔서도 검사합니다.
- 측정 정확도: 같은 창으로 자른 정답과 크기 최대 0.2 dB, 위상 최대 0.04 rad 차이 (44.1 kHz 녹음: 0.25 dB, 0.05 rad)
- 귀별 비율(같은 귀에서 오른쪽 스피커 / 왼쪽 스피커): H7 0.14 dB, 0.02 rad. H4는 0.5 dB, 0.09 rad인데, 이 머리는 같은 쪽 귀 응답에 높이가 거의 같은 봉우리가 14샘플 간격으로 두 개 있어서 분석과 정답이 6 ms 창을 0.3 ms 다르게 놓기 때문입니다. 녹음기 시계 차이는 −40.0 ppm으로 찾아냅니다.
- 점수는 정답 응답 그대로(평활 없음) 양쪽 귀에서 매긴 크로스토크 중간값입니다. 그 사람을 뺀 기본 블렌드보다 대역 평균 1.7–2.3 dB 좋아지고, 나빠지는 대역은 없습니다(좌우 따로 맞춤을 조심스럽게 바꾸기 전에는 2.6–3.5 dB: 가짜 녹음은 다섯 위치의 좌우 차이가 늘 같아서, 그 차이를 끝까지 따라가는 쪽이 유리합니다).
  - 2026-12-17까지는 필터를 만든 것과 같은 방식(좌우 평균, 1/6옥타브 평활)으로 매겨서 실제보다 좋게 나왔고(특히 고음), 좌우 따로 만든 필터는 그렇게 매길 수도 없습니다.
  - 가짜 녹음의 시계 차이는 예전에 직선 보간으로 흉내 냈는데, 그러면 4.5초 떨어진 왼쪽·오른쪽 스윕의 고음 응답이 서로 달라졌습니다(6 kHz 가까이에서 0.5 dB까지). 실제 녹음기에는 없는 현상이라 Lanczos 보간으로 바꿨습니다.
- SADIE 사람들은 기본 블렌드가 잘 맞는 편이라, 실제 사용자(동아시아인 귀, 실제 방)에서는 차이가 더 클 수 있습니다.
- 1.6–2.5 kHz는 음색 보호 한도(±3 dB) 때문에 측정해도 크게 달라지지 않습니다.

**첫 실제 측정 (2026-12-17, 일반 청취실 실측)**: 여기서 버그 네 개가 드러났습니다.
- 필터 설계의 위상 스무딩(위 "동작 원리" 참고).
- 측정 파일을 읽을 때의 위상 스무딩: 방에서 잰 비율은 반사로 생긴 골에서 위상이 튀는데, 펼친 위상의 평균이 이를 2π씩 잘못 이어 붙였습니다. 내 귀 파일만 단위 벡터 평균의 방향으로 다듬고 그 뒤에 펼칩니다(실험실 HRTF 세트는 예전 그대로).
- 귀 사이 시간차: 6 ms 전체의 300 Hz–1 kHz 위상 기울기라 방 반사에 휘었습니다(가운데 앉았는데 "152 us 다름", "1722 us"). 이제 1.5 kHz 아래 두 귀의 상호상관으로, 직접음 앞뒤 1 ms만 봅니다. SADIE 머리에서 각도에 따라 매끄럽게(1°당 약 10 us) 변합니다.
- 판정: 좌우 차이를 일부러 고개를 돌리는 위치 2·3까지 포함해 따졌습니다. 이제 정면 위치(1, 4, 5) 평균만 봅니다. 고개를 많이 돌린 위치는 180 us 넘으면 참고로만 알립니다(2026-12-17 밤까지는 300 us 넘으면 "다시 측정" 주의였지만, 고개 돌린 위치는 필터에 조금만 쓰여서 23:24 측정의 326 us도 정면 결과를 0.5 dB 안에서만 바꿨습니다).

**두 번째 측정(15:48, 안내를 cm로 바꾼 뒤)** 평가 방법: 위치마다 그 위치를 뺀 4곳으로 만든 필터로 매깁니다. 왼쪽·오른쪽 마이크 감도 차이는 √(g_L g_R)로 뺍니다. 그 차이를 그대로 두면 모든 필터가 실제보다 나쁘게 나옵니다. 크로스토크는 대역 중앙값입니다(XTC 끔 / 대형 머리 모델 / 내 귀):
- 125–400 Hz: −1.5 / −6.4 / −5.8 dB
- 400 Hz–1 kHz: −4.2 / −11.9 / −15.8 dB
- 1–1.6 kHz: −4.0 / −11.4 / −9.8 dB
- 1.6–2.5 kHz: −6.3 / −6.8 / −5.7 dB
- 2.5–3.5 kHz: −4.9 / −6.2 / −6.2 dB

위치 하나로 만든 필터를 같은 위치에서 매기면 400 Hz–1 kHz가 −17.9 dB이고, 1–1.6 kHz만 대형 머리 모델과 0.6 dB 차이로 비깁니다. 그러니 1–2.5 kHz에서 지는 건 계산 오류가 아닙니다. 고개를 조금만 움직여도 방에서 잰 비율이 달라지기 때문입니다.

**맞춤 방식 변경 (2026-12-17)**: 정면 자리(1, 5번)를 그 자리를 뺀 필터로 매긴 크로스토크(두 번째 측정 / 첫 측정, dB):

| 대역 | 대형 머리 모델 | 내 귀, minimax(전) | 내 귀, 가중 최소제곱(지금) |
|---|---|---|---|
| 125–400 Hz | −6.5 / −9.3 | −6.2 / −8.1 | −6.4 / −9.5 |
| 400 Hz–1 kHz | −11.5 / −11.6 | −17.5 / −14.4 | −18.0 / −15.7 |
| 1–1.6 kHz | −11.2 / −12.3 | −9.9 / −11.5 | −10.9 / −11.9 |
| 1.6–2.5 kHz | −8.0 / −8.8 | −7.0 / −9.4 | −8.3 / −10.7 |
| 2.5–3.5 kHz | −5.8 / −5.6 | −7.5 / −6.7 | −7.1 / −8.0 |

- 5곳 모두로 매겨도 1–1.6 kHz −11.6 / −11.1 dB(대형 머리 모델 −11.4 / −11.0)입니다. 125–400 Hz만 0.3 / 0.7 dB 못합니다.
- 잠깐 대형 머리 모델과 대역을 나눠 섞었지만(0.4–0.8 kHz만 내 귀) 내 귀 실측값만 쓰도록 되돌렸습니다.

**어디까지 지울 수 있나 (BACCH 같은 "14 dB 이상"과 비교)**: 같은 측정에서 계산한 한계입니다(두 번째 측정, dB).

| 조건 | 125–400 | 400–1k | 1–1.6k | 1.6–2.5k | 2.5–3.5k |
|---|---|---|---|---|---|
| 같은 자리, 이상적 필터, ±3 dB | −8.2 | −37.1 | −26.3 | −14.6 | −20.9 |
| 다시 앉음(1↔5번), 이상적 필터, ±3 dB | −8.5 | −27.4 | −13.9 | −14.3 | −13.6 |
| 다시 앉음, 이상적 필터, 한도 없음 | −31.1 | −34.6 | −24.8 | −22.4 | −19.7 |
| 정면 자리, ClearXTC ±3 dB (지금) | −6.0 | −17.9 | −10.7 | −8.4 | −7.1 |
| 정면 자리, ClearXTC ±6 dB (시험) | −8.8 | −21.0 | −15.7 | −11.6 | −8.0 |

- 머리 모델 메뉴의 **"내 귀 측정값, 사이드 ±6 dB (시험)"**이 위 ±6 dB 필터입니다(2026-12-17, 들어 보고 비교하려고 넣음). 측정 파일과 맞춤 방식은 "내 귀 측정값"과 같고 한도만 다릅니다. 옆 소리 크기가 최대 ±6 dB 바뀌고, 한쪽으로만 나오는 소리의 출력 피크가 ±3 dB일 때보다 최대 약 2 dB 높아질 수 있습니다(리미터가 막음). 측정 파일이 없으면 기본 블렌드(±3 dB)를 썼습니다(지금은 XTC 꺼짐). 다시 측정해서 적용해도 이 선택은 그대로 둡니다.
- 깊이를 가장 크게 막는 건 사이드 ±3 dB 한도입니다. 특히 저음은 어떤 필터로도 −8 dB 정도가 끝입니다. 저음을 지우려면 사이드를 크게 올려야 하는데, 한도가 이를 막습니다.
- 같은 자리에서 머리를 움직이지 않고 재면 ±3 dB 안에서도 중역은 −15 dB보다 깊게 지울 수 있습니다. 1024탭 FIR(당시 4 ms 지연)과 한도 맞춤 단계가 그중 일부를 잃습니다. 지연을 8 ms로 늘리면 같은 자리에서는 1.5–3.6 dB 깊어지지만, 고개를 움직이면 이득이 없어 그때는 그대로 뒀습니다(좌우 따로 맞춤과 함께 다시 매겨 2026-12-17에 8 ms로 바꿈, 아래 참고).
- 표의 ClearXTC 두 줄은 아래 저음 위상 수정 뒤의 값입니다(전에는 ±3 dB −6.4 / −18.0 / −10.9 / −8.3 / −7.1, ±6 dB −9.0 / −20.5 / −16.4 / −11.4 / −8.0).

**저음 위상과 그 밖의 수정 (2026-12-17)**
- **내 귀 필터가 60 Hz 아래 옆 소리를 깎던 문제**: 두 번째 측정(지금 쓰는 것)으로 만든 필터가 60 Hz 아래 사이드를 −3 dB(±6 dB 선택지는 20 Hz에서 −6.5 dB) 깎았습니다. 머리 모델은 같은 곳에서 +2.5 dB입니다. 측정 창(직접음 앞 2.5 ms, 뒤 6 ms)은 그렇게 낮은 소리를 구분하지 못하는데, 거기서 잰 좌우 비율이 1보다 조금 컸습니다(20–40 Hz에서 +0.4 dB). 그러면 목표 위상이 20 Hz에서 −120° 쪽으로 가는데, 실제 필터는 0 Hz에서 실수여야 하므로 그대로 만들 수 없습니다. 그래서 FIR이 무너져 한도 바닥에 붙었습니다.
  - 이제 내 귀 측정 파일에서는 60 Hz 아래 목표 위상을 0 Hz에서 0°가 되도록 곧게 줄입니다(크기는 그대로, `kOwnEarsPhaseTaperHz`). 60 Hz 아래 사이드 이득은 +2.5–3.0 dB(±6 dB: +5.4–6.0 dB)입니다.
  - 정면 자리 크로스토크(두 번째 측정, 125–400 / 400–1k / 1–1.6k / 1.6–2.5k / 2.5–3.5k, dB): ±3 dB −6.4 −18.0 −10.9 −8.3 −7.1 → −6.0 −17.9 −10.7 −8.4 −7.1, ±6 dB −9.0 −20.5 −16.4 −11.4 −8.0 → −8.8 −21.0 −15.7 −11.6 −8.0. 첫 측정은 문제가 없었고 0.1 dB 넘게 바뀌지 않았습니다.
  - 줄이기 시작하는 주파수는 60 Hz가 가장 손해가 적었습니다(100 Hz는 150–200 Hz에서 1.5 dB 손해). 머리 모델 필터는 그대로입니다(목표 위상이 원래 0° 근처에서 끝남).
- **패널 맨 위 설명**: 머리 모델과 상관없이 늘 "사이드 −3~+3 dB, minimax"라고 했습니다. 이제 고른 모델을 따라 내 귀 측정값은 "가중 최소제곱(정면 자세 중심)", ±6 dB 선택지는 "사이드 −6~+6 dB, 시험"이라고 씁니다. 측정 화면의 [이 측정값 쓰기] 버튼도 ±6 dB 선택지를 골라 두었으면 그대로 둔다고 알립니다.
- **측정 파일을 다시 읽지 않던 문제**: 새 내 귀 파일을 처음 봤을 때 잠깐 열 수 없으면(바이러스 검사, 복사 중) 이미 본 파일로 표시해서, 파일이 다시 바뀌거나 오디오가 다시 시작될 때까지 새 측정값을 쓰지 않았습니다. 이제 읽기에 성공했을 때만 본 것으로 표시하고 1초마다 다시 시도합니다.
- 디버그 빌드에서 352.8/384 kHz일 때 맞는 필터에도 지연 검사가 실패하던 것을 고쳤습니다(실제 소리와는 상관없음).

**왼쪽·오른쪽 스피커 필터를 따로 (2026-12-17, BACCH처럼 실제 2×2를 씀)**
- 지금까지는 머리와 방이 좌우 대칭이라고 보고 사이드 필터 하나를 두 스피커에 같이 썼습니다. 이제 내 귀 측정값으로 **왼쪽 스피커 필터 hL과 오른쪽 스피커 필터 hR을 따로** 만듭니다: 왼쪽 = 센터 + hL·사이드, 오른쪽 = 센터 − hR·사이드. 센터는 여전히 그대로 지나가므로 모노 소리는 전혀 처리되지 않습니다.
- 맞추는 식: 귀마다 같은 마이크로 잰 두 스피커의 비율(왼쪽 귀 x = 오른쪽 스피커 / 왼쪽 스피커, 오른쪽 귀 y = 왼쪽 스피커 / 오른쪽 스피커)로, 각 귀에서 반대쪽 채널이 지워지게 hL, hR을 주파수마다 맞춥니다. 마이크 감도 차이는 같은 귀 안에서 지워지고, 두 스피커와 방의 차이는 남아서 필터가 따라갑니다. 실제 크로스토크 비율을 최소제곱으로 맞추고(4번 다시 가중), 대칭 필터에서 시작합니다(`kPerEarLambda`).
  - 듣는 자세(위치 1, 5)에만 맞춥니다. 고개를 돌린 위치 2, 3을 넣으면 그 자리의 훨씬 큰 좌우 차이에 끌려가 정면에서 0.4–1 kHz가 3–4 dB 나빠졌고, 몸을 기울인 위치 4도 1 dB까지 손해였습니다.
  - 좌우 따로는 100–200 Hz에서 시작해 2–3 kHz에서 끝나고, 그 밖에서는 두 필터가 대칭 필터 그 자체입니다. 그 아래는 6 ms 창이 구분하지 못하고, 그 위는 앉을 때마다 달라집니다. 두 필터가 각각 엔벨로프(±3 또는 ±6 dB) 안에 있습니다.
  - 두 필터의 차이에 벌점을 줘서(`kPerEarLambda` = 1) 측정이 분명히 말하는 차이만 따라갑니다.
- 이를 위해 **측정 분석이 두 스피커를 같은 시간축과 크기에 둡니다**(XTCH 버전 2). 전에는 스윕마다 자기 크기와 도착 시각으로 맞춰서 스피커 사이의 차이가 사라졌습니다. 녹음기와 PC의 시계 차이는 같은 자세인 위치 1과 5(58초 간격)의 도착 시각으로 구해 지웁니다(실측 예: +13, +15 ppm, 4.5초 간격인 왼쪽·오른쪽 스윕 사이에서 60–70 us). 분석 결과에 두 스피커 소리가 귀에 닿는 시간 차를 함께 적습니다(실측 예: 3–21 us, 거리로 1 cm 안).
  - 버전 1 파일(예전 측정)도 그대로 읽고, 그때는 예전처럼 필터 하나를 씁니다. 화면 아래 줄에 "옛 측정 파일"이라고 나오면 [내 귀 측정]에서 그 녹음을 다시 분석해 [이 측정값 쓰기]를 누르면 됩니다.
- 효과 (실측 세 번, 귀별 크로스토크 중간값, 정면 위치 1·5, 회차마다 "그 위치를 뺀 필터"와 "다른 두 회차 측정으로 만든 필터"로 매긴 아홉 경우의 평균, 실제 FIR, 125–400 / 400–1k / 1–1.6k / 1.6–2.5k / 2.5–3.5k Hz, dB):
  - ±3 dB: 대칭 −6.6 −14.7 −10.3 −8.7 −6.2 → 좌우 따로 −6.4 −14.8 −10.7 −9.0 −6.2
  - ±6 dB: 대칭 −9.0 −16.3 −11.9 −9.9 −6.7 → 좌우 따로 −8.8 −17.3 −12.6 −10.0 −6.6
  - 다섯 위치 모두(고개 돌림 포함)로 매기면 400 Hz–1 kHz가 0.3 dB(±3) / 1.0 dB(±6) 좋아집니다. 아홉 경우 중 가장 나쁜 경우도 대칭보다 1.0 dB 넘게 나빠진 대역은 없습니다.
  - 이득이 작은 까닭: 실제 방에서 잰 좌우 차이가 회차마다(앉을 때마다) 꽤 다릅니다. 좌우 따로 맞춤은 같은 자리에 똑같이 앉을 때만 그 차이를 맞힙니다.
  - **처음 버전(같은 날 23:17 설치)은 고쳤습니다.** 벌점 0.1, 3.5 kHz까지, 위치 1·4·5, 그리고 대역 밖에서도 대칭 필터 대신 좌우 따로 맞춘 두 필터의 평균을 썼습니다. 측정 두 번으로는 좋아 보였지만(위 표 방식으로 ±3 dB 400 Hz–1 kHz −14.5 → −14.9), 23:24 세 번째 측정까지 넣으니 ±3 dB 400 Hz–1 kHz가 대칭보다 0.7 dB 나쁘고(−14.7 → −14.0), 한 경우는 2.7 dB(±6 dB 2.5–3.5 kHz는 3.8 dB) 나빴습니다. 세 번째 측정만으로 매기면 그 버전은 400 Hz–1 kHz에서 대칭보다 2.5 dB 나빴습니다.
- 화면: 내 귀 측정값을 쓰면 맨 위 설명이 "왼쪽·오른쪽 스피커 필터를 따로 맞춤"이 되고, 두 스피커의 출력 이득 곡선(주황, 노랑)과 측정 위치·양쪽 귀의 크로스토크가 나옵니다. 스피커 각도 칸은 처음에는 잠그기만 했고, 지금은 없앴습니다.
- 플러그인은 사이드 신호를 2채널 컨볼루션 하나로 돌립니다(채널 0 = hL, 1 = hR, 대칭 모델은 같은 필터 두 번).

**각도 설정 삭제와 8 ms 지연 (2026-12-17 밤)**
- 스피커 각도 설정을 지웠습니다(위 "파라미터" 참고).
- 모델링 지연을 4 ms에서 8 ms로 늘렸습니다(`Params::delay48k` 192 → 384, 총 지연 5.5 → 9.5 ms). 저음의 사이드 필터는 한도에 걸린 적분기 모양(80–250 Hz 위상 약 −80°)이라 큰 봉우리 **앞쪽** 시간이 필요한데, 4 ms로는 FIR이 한도보다 약 2 dB 낮게만 만들어졌습니다.
  - 측정 세 번, 실제 좌우 따로 FIR, 아홉 경우 평균, 정면 1·5, 125–400 / 400–1k / 1–1.6k / 1.6–2.5k / 2.5–3.5k Hz:
    - ±6 dB: 4 ms −8.8 −17.3 −12.6 −10.0 −6.6 → 8 ms −10.0 −17.5 −13.4 −10.2 −6.7
    - ±3 dB: 4 ms −6.4 −14.8 −10.7 −9.0 −6.2 → 8 ms −7.1 −15.0 −11.2 −9.1 −6.2
  - 나빠진 대역은 없고, 6 ms는 그 절반쯤이었습니다.
- 시험했지만 넣지 않은 것:
  - 가중 최소제곱 FIR(1/f 가중): 저음 0.2–0.5 dB, 고음 사이드가 0.3 dB 흔들림
  - 1536탭: 이득 없음
  - 여러 측정 합치기: 다음에 앉을 때 125 Hz–1.6 kHz는 0.1–0.5 dB 좋아지지만 2.5–3.5 kHz가 0.3–0.7 dB 나빠짐
  - 필터가 끈 것보다 나쁜 대역은 끄기: 23:24 측정의 1.25 kHz 왼쪽 귀(XTC를 꺼도 반대쪽 소리가 8.5 dB 더 큰 좁은 골)의 "가장 안 맞는 곳" +21 dB를 +17 dB로만 줄이고, 1–1.6 kHz 중간값을 1–2 dB 잃음
  - 사이드 ±9 dB: 저음이 ±6 dB보다 2.5 dB 깊지만 옆 소리 음색 변화가 커서 참고로만 남김
- 음색을 더 바꾸지 않는 개선을 더 찾아봄(2026-12-18, 같은 아홉 경우, ±6 dB). 모두 넣지 않았습니다.
  - 2.5 kHz 위만 엔벨로프를 좁힘(±4 또는 ±3): 고음 사이드 이득 변화가 20–50% 줄지만 정면 2.5–3.5 kHz가 0.3–0.5 dB 얕아짐. 음악(사이드가 센터보다 6 dB 작을 때)에서는 고음 레벨 차이가 0.7 dB 이하라 줄여도 0.3 dB 정도
  - 고음만 더 스무딩(1/4–1/2옥타브): 정면 1.6–3.5 kHz가 0.2–0.6 dB 얕아짐
  - 좌우 따로 맞춤 범위를 3.5–4 kHz까지 넓힘: 2.5–3.5 kHz가 0.5 dB 얕아짐. 60 Hz부터: 저음 0.2 dB 얕아짐
  - λ 0.5 / 2.0, 위치 가중치(정면만 강하게, 고루): 0.1–0.3 dB 안에서 오르내림
  - 결론: 같은 측정으로 맞춘 필터를 그 측정에 다시 대도 다른 날 앉은 자리보다 0.5–1.5 dB만 깊습니다. 저음은 엔벨로프(= 음색 변화)가, 2–3.5 kHz는 같은 자세로 돌아와도 생기는 mm 단위 머리 위치 차이가 한계입니다.
  - 세 측정 중 어느 것으로 만든 필터가 다른 두 자리에 잘 맞는지도 봤습니다. 23:24 측정(설치된 것)이 1–3.5 kHz에서 가장 좋고(정면 1–1.6 kHz −14.7 dB, 다른 둘은 −12.7/−12.1), 15:48 측정은 저음만 좋습니다(−11.0 대 −9.1). 그대로 둡니다.
- BACCH를 따라 해 본 것(2026-12-18, 같은 아홉 경우, ±6 dB). 모두 넣지 않았습니다.
  - XTC를 고음까지(BACCH처럼): 끄는 구간을 3.5–6 kHz에서 6–9 / 8–12 / 10–15 kHz로 올리고 4 kHz 위는 ±2–3 dB만 허용. 정면 3.5–10 kHz 크로스토크가 XTC를 끈 것보다 0.2–1.3 dB 나빠짐(±6 dB 그대로면 1.3 dB). 고음은 mm 단위 머리 위치에 따라 바뀌어 고정 필터로는 지울 수 없습니다(BACCH는 헤드 트래킹으로 보완).
  - 귀 세부 모양 살리기(스무딩 1/6 → 1/12, 1/24옥타브): 400 Hz–1 kHz가 0.3–0.8 dB 깊어지지만 저음 0.5–0.8 dB, 2.5–3.5 kHz 0.4 dB 얕아지고, 다른 날 앉은 자리에서 1 dB 넘게 나빠지는 경우가 2–13번.
  - XTC를 켠 채 귀에서 다시 재는 확인 측정(BACCH-dSP): 필터 자체가 측정 창(직접음 뒤 6 ms)보다 길어 깨끗이 자를 수 없고, 정보는 XTC 없이 한 번 더 잰 것과 같아(선형 시스템) 위 아홉 경우 채점이 이미 그 역할을 합니다.
  - 설계는 이미 BACCH와 같은 원리입니다(평평한 엔벨로프, 귀 측정, 실제 2×2, 여러 자세). 당시 제외했던 헤드 트래킹은 2026-12-21 네이티브 120 Hz 광학 헤드트래킹으로 추가되었습니다.

**BACCH 방식 선택지 (2026-12-18, 사이드 ±3 dB)**
위의 "나빠진다"는 주로 다른 날 다시 앉은 자리로 매긴 결과입니다. 같은 측정 안에서(정면 위치 1로 만든 필터를 몇 분 뒤 같은 자세의 위치 5에 대 봄) 한 자세에 딱 맞춘 이상적인 필터는 400 Hz–1 kHz / 1–2.5 kHz / 2.5–3.5 kHz / 3.5–5 kHz / 5–10 kHz에서 −27.5 / −20.9 / −15.0 / −15.8 / −7.2 dB였고 ClearXTC는 −18.9 / −12.6 / −6.7 / −7.4 / −4.6 dB였습니다. 다른 날 앉은 자리에서는 딱 맞춘 필터가 −18.1 / −10.4 / −4.1 / −7.4 / −2.6 dB(2.5 kHz 위는 XTC를 끈 것과 같거나 나쁨), ClearXTC가 −16.8 / −11.2 / −6.7 / −8.2 / −4.6 dB입니다. BACCH는 잰 자리에 앉아 있다고 보고(움직임은 헤드 트래킹으로 보정) 앞쪽에 겁니다.

매번 재는 번거로움 없이 측정 한 번으로 BACCH 쪽에 거는 선택지를 시험했습니다: 머리 모델 **"내 귀 측정값, BACCH 방식 (시험)"** (`Params::exactSpot`, `kExactSpotLambda` 주석).
- 정면 자세(위치 1, 5)에만 맞춤, 고개 돌린 위치는 쓰지 않음
- 모든 주파수에서 왼쪽·오른쪽 스피커 필터를 따로(λ 0.1)
- 귀 세부 모양 살림: 측정과 설계 스무딩 1/6 → 1/24옥타브(크기와 위상 모두). 그래서 측정 파일을 한 번 더 읽어 둡니다(`myEarsFine`)
- 2048탭(지연과 지연 시간은 그대로 9.5 ms)
- 사이드 한도 ±3 dB("내 귀 측정값"과 같음). 처음에는 ±6 dB(2.5 kHz 위만 ±3 dB)로 넣었다가 음색 변화가 더 작은 ±3 dB로 두었습니다. 설계 코드는 ±3 dB보다 넓은 한도를 받으면 2.5 kHz 위만 ±3 dB로 줄입니다. ±6 dB 그대로면 2.5–6 kHz에서 사이드가 +6 dB까지 올라가 음악(사이드가 센터보다 6 dB 작을 때)이 최대 2 dB 커졌고, 얻는 것은 0.4–1.5 dB였기 때문입니다.

실제 FIR로 세 측정을 매긴 결과(125–400 / 400–1k / 1–1.6k / 1.6–2.5k / 2.5–3.5k / 3.5–5k Hz):

| | 125–400 | 400–1k | 1–1.6k | 1.6–2.5k | 2.5–3.5k | 3.5–5k |
|---|---|---|---|---|---|---|
| XTC 끔 (정면) | −2.1 | −4.2 | −3.8 | −6.7 | −3.9 | −8.2 |
| 같은 자리, 내 귀 측정값 (±3) | −7.4 | −15.4 | −11.6 | −9.7 | −6.0 | −7.8 |
| 같은 자리, **BACCH 방식 (±3)** | −7.2 | −17.6 | −14.2 | −12.3 | −10.6 | −11.5 |
| 다른 날 자리, 내 귀 측정값 (±3) | −6.9 | −14.8 | −11.0 | −8.7 | −6.4 | −8.2 |
| 다른 날 자리, **BACCH 방식 (±3)** | −6.9 | −15.0 | −10.6 | −8.1 | −3.7 | −8.9 |
| XTC 끔 (고개 돌림·몸 앞으로) | −1.5 | −4.4 | −3.1 | −5.4 | −5.8 | −8.2 |
| 같은 자리 고개 돌림, 내 귀 측정값 (±3) | −4.8 | −9.4 | −3.0 | −5.1 | −4.7 | −7.8 |
| 같은 자리 고개 돌림, BACCH 방식 (±3) | −4.9 | −9.9 | −3.2 | −5.0 | −3.1 | −7.7 |
| 같은 자리, ±6 dB 선택지 | −10.7 | −18.9 | −13.9 | −10.9 | −6.8 | −7.6 |
| 같은 자리, BACCH 방식을 ±6 dB로 | −10.2 | −23.2 | −18.3 | −14.2 | −10.8 | −11.5 |
| 다른 날 자리, ±6 dB 선택지 | −9.6 | −16.8 | −13.2 | −9.8 | −6.6 | −8.2 |
| 다른 날 자리, BACCH 방식을 ±6 dB로 | −9.3 | −18.0 | −12.1 | −8.8 | −3.7 | −8.9 |

- 잰 자리에 앉아 있으면 400 Hz–5 kHz가 2–4.5 dB 깊고, 다시 앉으면 1–3.5 kHz가 0.4–2.7 dB 얕습니다(2.5–3.5 kHz는 XTC를 끈 것과 비슷). 고개를 돌린 위치는 둘이 비슷합니다(2.5–3.5 kHz만 1.6 dB 얕음). ±6 dB로 해도 이 차이는 거의 같습니다.
- 음색: ±3 dB에서 음악(사이드가 6 dB 작을 때) 변화는 모든 대역에서 +0.8 dB 이하입니다(내 귀 측정값: 저음 +0.9 dB, 그 위 +0.3 dB 이하). 저음 사이드 이득도 비슷합니다(20–125 Hz 최대 +3.1 dB, 내 귀 측정값 +3.2 dB). ±6 dB였을 때는 1 kHz 아래 −0.7~+2.1 dB, 1–2.5 kHz 최대 +1.1 dB, 그 위 +0.8 dB였습니다.
- 넣지 않은 것: XTC를 8–12 kHz까지(같은 자리 5–10 kHz +0.9 dB, 다시 앉거나 고개를 돌리면 XTC를 끈 것보다 1–2 dB 나쁨), 12 ms 지연(125–400 Hz +1.4 dB, 지연 시간 4 ms 더), 4096탭(2048과 같음).
- 다시 측정해서 적용해도 이 선택은 그대로 둡니다.
- 귀로 비교할 수 있게 "내 귀 측정값, BACCH 방식 ±6 dB (시험)"도 넣었습니다(머리 모델 6번, 2.5 kHz 위는 ±3 dB).
- **버그 (2026-12-18 수정)**: 저장된 상태를 읽을 때 머리 모델 번호가 4.5보다 크면 기본 블렌드로 되돌렸습니다(선택지가 다섯 개일 때 만든 한도). 그래서 BACCH 방식(5번)을 골라도 패널을 다시 열거나 오디오 엔진이 config.txt를 읽으면 기본 블렌드로 바뀌었고, 실제 소리도 기본 블렌드였습니다(설치본을 config.txt 상태로 그대로 띄워 확인). 이제 한도는 메뉴 길이를 따르고, 모든 머리 모델이 저장 후 새 인스턴스에서 그대로 복원되는지 테스트합니다.

**실제 플러그인으로 확인 (2026-12-18)**: 고친 빌드를 config.txt 상태 그대로 띄워 2×2 응답을 뽑고(설계 필터와 차이 6e-08), 실측 귀 응답 세 개(가공하지 않은 1/48옥타브 데이터)로 귀마다 크로스토크를 매긴 중간값입니다(dB, 125–400 / 400–1k / 1–1.6k / 1.6–2.5k / 2.5–3.5k / 3.5–5k Hz). 필터는 모두 23:24 측정으로 만든 것입니다.

| | 23:24 정면 (만든 데이터 그대로) | 다른 측정 (15:17) 정면 | 다른 측정 (15:48) 정면 |
|---|---|---|---|
| XTC 끔 | −2.1 −4.6 −3.6 −5.8 −4.1 −10.1 | −2.6 −4.1 −3.8 −7.0 −3.6 −7.6 | −1.5 −4.0 −4.1 −7.3 −3.9 −6.8 |
| 0 기본 블렌드 | −6.5 −12.0 −8.6 −7.6 −5.7 −10.1 | −8.9 −13.7 −10.2 −7.0 −6.1 −7.3 | −6.3 −11.8 −11.6 −7.5 −5.4 −7.1 |
| 3 내 귀 측정값 (±3) | −6.2 −15.5 −10.6 −9.0 −6.7 −9.5 | −8.2 −14.7 −11.8 −9.1 −6.8 −7.3 | −5.5 −14.3 −11.4 −8.4 −6.2 −6.6 |
| 4 내 귀 ±6 dB | −9.9 −20.0 −10.4 −9.5 −6.5 −9.4 | −10.2 −16.2 −15.2 −9.8 −7.9 −7.5 | −8.1 −16.0 −14.3 −9.3 −7.4 −6.6 |
| 5 BACCH 방식 (±3) | −6.4 −17.3 −12.7 −12.0 −12.9 −13.1 | −8.6 −13.9 −8.7 −6.4 −3.5 −9.3 | −5.7 −13.8 −8.3 −6.1 −2.2 −7.1 |
| 6 BACCH 방식 ±6 dB | −9.2 −23.4 −15.7 −13.9 −13.0 −13.1 | −10.8 −17.8 −8.7 −6.9 −3.5 −9.3 | −7.4 −16.1 −8.6 −6.5 −2.2 −7.2 |

- 23:24와 똑같이 앉으면 BACCH 방식이 가장 깊습니다(1–5 kHz에서 내 귀 측정값보다 2–6 dB). 패널 그래프도 이 측정으로 계산하므로 이쪽에 가깝습니다.
- 다른 두 측정처럼 앉으면 BACCH 방식은 1.6–3.5 kHz에서 XTC를 끈 것과 같거나 나쁘고, 내 귀 측정값(3, 4번)이 1–3.5 kHz에서 2–4 dB 낫습니다. 기본 블렌드도 이 경우 1–3.5 kHz에서 BACCH 방식보다 낫습니다.
- 지금 앉는 자리가 어느 쪽에 가까운지는 측정 없이는 알 수 없습니다. 평소 자리에서 한 번 더 재고 분석만 하면(적용하지 않아도 됨) 이 표에 한 열을 더해 각 선택지를 그 자리에서 매길 수 있습니다. XTC를 켠 채 귀에서 재는 것과 같은 결과입니다(선형 시스템).


**평소 자리에서 다시 잰 결과 (2026-12-18 03:11)**: 평소 자리, 평소 자세로 한 번 더 측정한 결과입니다(판정 좋음). 정면 자세의 귀 응답이 23:24와 중간값 2–4 dB 달랐습니다. 실제 플러그인 출력으로, 한 측정으로 만든 필터를 다른 측정의 자리에서 매긴 여섯 경우(23:24 필터를 03:11·15:17·15:48 자리에서, 03:11 필터를 23:24·15:17·15:48 자리에서)의 평균입니다(dB, 정면).

| | 125–400 | 400–1k | 1–1.6k | 1.6–2.5k | 2.5–3.5k | 3.5–5k |
|---|---|---|---|---|---|---|
| XTC 끔 | −2.0 | −4.3 | −3.6 | −6.7 | −4.1 | −7.7 |
| 0 기본 블렌드 | −7.3 | −12.1 | −10.1 | −7.1 | −6.5 | −7.8 |
| 3 내 귀 측정값 (±3) | −7.0 | −14.0 | −11.2 | −8.7 | −6.3 | −6.9 |
| 4 내 귀 ±6 dB | **−9.5** | −15.6 | **−13.0** | **−9.7** | **−6.6** | −6.5 |
| 5 BACCH 방식 (±3) | −6.8 | −13.7 | −9.6 | −7.9 | −4.3 | −7.3 |
| 6 BACCH 방식 ±6 dB | −9.2 | **−15.9** | −10.2 | −8.3 | −4.3 | −7.3 |
| (참고) 잰 자리 그대로, 6 BACCH ±6 dB | −10.0 | −22.2 | −18.6 | −12.6 | −12.8 | −12.4 |
| (참고) 잰 자리 그대로, 4 내 귀 ±6 dB | −10.2 | −18.0 | −12.2 | −9.4 | −7.1 | −7.3 |

- 잰 자리 그대로면 BACCH 방식이 훨씬 깊지만, 다시 앉으면 그 이득이 사라집니다. 23:24 BACCH 필터는 03:11 자리에서 1–1.6 kHz가 −12.7 → −6.8 dB, 2.5–3.5 kHz가 −12.9 → −5.4 dB(XTC 끔 −5.3)였습니다.
- 다시 앉은 경우에는 "내 귀 측정값"이 1–3.5 kHz에서 BACCH 방식보다 0.8–2.8 dB 낫고, BACCH 방식은 2.5–3.5 kHz에서 XTC를 끈 것과 비슷합니다(가장 나쁜 경우 1–3.5 kHz −2.2 dB, 내 귀 측정값은 −5.5 dB 이하).
- 매번 재지 않는다면 "내 귀 측정값"(음색을 덜 바꾸려면 ±3, 더 깊게는 ±6)이 맞습니다. BACCH 방식은 머리 받침 등으로 늘 같은 자세가 될 때만 이득입니다.

**네 측정 합치기와 고정 필터의 한계 (2026-12-18)**: 앉을 때마다 달라지는 자세에 맞추려고, 이미 잰 네 측정(15:17, 15:48, 23:24, 03:11)의 다섯 위치를 모두 한 세트로 합쳐 필터를 만들어 봤습니다. 플러그인과 같은 설계 코드(합치지 않으면 설치된 필터와 6e-08까지 같음)를 썼습니다. 세 측정을 합친 필터를 나머지 한 측정의 자리에서 매긴 네 경우와, 한 측정 필터를 다른 세 자리에서 매긴 열두 경우를 비교했습니다(dB, 정면).

| | 125–400 | 400–1k | 1–1.6k | 1.6–2.5k | 2.5–3.5k | 3.5–5k |
|---|---|---|---|---|---|---|
| XTC 끔 | −2.0 | −4.5 | −3.4 | −6.5 | −4.2 | −8.0 |
| 내 귀 ±3, 한 측정 (지금) | −6.9 | −14.1 | −11.0 | −8.5 | −6.7 | −7.4 |
| 내 귀 ±3, 세 측정 합침 | −7.4 | −14.4 | −11.0 | −8.6 | −6.8 | −7.1 |
| 내 귀 ±6, 한 측정 (지금) | −9.7 | −15.9 | −12.6 | −9.5 | −6.7 | −7.1 |
| 내 귀 ±6, 세 측정 합침 | −9.9 | −16.5 | −12.6 | −9.7 | −6.6 | −7.0 |
| BACCH ±6, 한 측정 (지금) | −9.4 | −16.6 | −11.9 | −8.9 | −4.4 | −7.7 |
| BACCH ±6, 세 측정 합침 | −9.8 | −17.5 | −12.3 | −9.0 | −5.2 | −8.0 |

- 내 귀 측정값은 합쳐도 0.6 dB 이하로만 달라지고, 측정마다 나빠지는 대역도 있어 넣지 않았습니다(고개를 돌린 위치 2–4도 0.2 dB 안).
- BACCH 방식은 합치면 0.1–0.9 dB 좋아지고 가장 나쁜 경우(1–3.5 kHz)가 +1.2 dB(끈 것보다 나쁨)에서 −1.4 dB로 줄지만, 여전히 내 귀 측정값보다 1–3.5 kHz에서 얕습니다.
- 이상적인 필터(FIR 손실 없음)로 네 측정을 모두 보고 맞춰 같은 네 측정에 매긴 값, 즉 어떤 고정 필터도 넘을 수 없는 값은 ±3에서 −8.8 / −17.0 / −12.1 / −9.2 / −6.3 / −8.6 dB입니다. 한 측정 필터를 다른 자리에 댄 값(이상적인 필터 −8.2 / −15.0 / −11.1 / −8.5 / −5.1 / −7.6)과 0.6–2 dB 차이입니다. 패널 숫자(잰 자리 그대로, −9.4 / −18.6 / −15.1 / −10.9 / −7.5 / −8.9)와의 나머지 차이는 앉을 때마다 달라지는 자세나 마이크 위치 때문이라 필터로는 메울 수 없습니다.
- 같은 평소 자리의 두 측정(23:24, 03:11)은 두 스피커 소리가 닿는 시간 차가 50 us(옆으로 약 2 cm), 왼쪽 귀의 머리 그림자가 2.4 dB 달랐습니다. 하지만 옆으로 2 cm 옮긴 것만 계산하면 BACCH 방식이 여전히 앞서므로, 차이는 고개 각도·높이나 마이크 위치에서 온 것으로 봅니다(3 cm부터는 옆 이동만으로도 2.5 kHz 위가 사라짐).

**사이드 한도 풀기 (2026-12-18, 머리 모델 7, 8번)**: 사이드 한도를 ±3에서 ±30 dB까지 넓혀 매겼습니다. 플러그인과 같은 설계 코드, 네 측정으로 각각 만든 필터, 정면, 다른 자리 = 한 측정 필터를 다른 세 측정의 자리에서 매긴 열두 경우입니다(dB).

| 내 귀 측정값, 다른 자리 | 125–400 | 400–1k | 1–1.6k | 1.6–2.5k | 2.5–3.5k | 3.5–5k | 가장 나쁜 경우 1–3.5k |
|---|---|---|---|---|---|---|---|
| XTC 끔 | −2.0 | −4.5 | −3.4 | −6.5 | −4.2 | −8.0 | |
| ±3 | −6.9 | −14.1 | −11.0 | −8.5 | −6.7 | −7.4 | −5.8 |
| ±6 | −9.7 | −15.9 | −12.6 | −9.5 | −6.7 | −7.1 | −5.2 |
| ±9 | −12.0 | −16.0 | −12.3 | −8.9 | −6.4 | −7.1 | −4.3 |
| ±12 | −13.5 | −15.9 | −11.7 | −8.5 | −6.2 | −7.1 | −4.0 |
| ±15 / ±20 / ±30 | −13.6 / −13.5 / −13.3 | −15.9 | −11.3 / −11.1 / −11.1 | −8.5 | −6.1 | −7.1 | −4.0 |
| **±6, 100–300 Hz만 ±12 (7번)** | **−13.1** | −15.9 | −12.7 | −9.5 | −6.7 | −7.1 | −5.1 |

- 한도를 통째로 넓히면 저음만 깊어지고(±12에서 멈춤) 1–3.5 kHz는 오히려 얕아지며, 사이드가 20–50 Hz에서 +12 dB 넘게 올라갑니다(우퍼만 더 움직이고 들리는 크로스토크 차이는 없음).
- 그래서 ±6 dB에 100–300 Hz만 ±12 dB로 열었습니다(50 Hz 아래와 600 Hz 위는 ±6, 그 사이는 로그 직선; `xtc::kBassEnvelopeHz`). 다른 자리 저음이 3.4 dB 깊어지고 나머지는 ±6과 같습니다. 잰 자리 그대로면 저음 −10.7 → −16.8 dB입니다.
- BACCH 방식 ±6에도 같은 것을 넣었습니다(8번): 다른 자리 −9.4 → −13.8 dB, 잰 자리 그대로 −10.4 → −19.9 dB(400 Hz–1 kHz −23.5 → −26.7). 1–3.5 kHz에서 다시 앉았을 때 약한 점은 그대로입니다.
- 대가: 옆 소리가 100–300 Hz에서 최대 12 dB 커집니다(사이드가 센터보다 6 dB 작은 음악이 500 Hz 아래에서 최대 +5.6 dB, ±6은 +2.1 dB). 한쪽 채널만 나오는 저음은 최대 +7.3 dB(±6은 +3.3 dB)라 리미터가 더 자주 일할 수 있습니다. 센터(보컬 등)는 그대로입니다.

**2.5–3.5 kHz 개선 시도 (2026-12-18)**: 이 대역만 손봐 매겼습니다. 7번 설정, 네 측정, 다시 앉은 열두 경우(정면, dB)입니다. 다시 앉은 평균은 7번 −6.7, zBACCH2 −7.2입니다.
- 앉은 자리별로 보면 zBACCH2가 앞서는 것은 03:11 자리 하나뿐입니다. 15:17, 15:48, 23:24, 03:11 자리에서 zBACCH2는 −6.8 / −6.6 / −4.9 / −10.6, 7번은 −7.1 / −6.6 / −5.4 / −7.9입니다. 가장 나쁜 자리(23:24)는 7번이 낫고, dB 대신 세기로 평균하면 −6.8 대 −6.65로 사실상 같습니다.
- 설계 바꾸기는 모두 그대로이거나 나빴습니다.
  - 2–2.6 kHz 위에서 정면 위치만 보기: −6.2
  - 돌린 위치 빼기: −6.4
  - 돌린 위치 더 보기: −5.8
  - 귀별 대역을 1.5–2.5 kHz로: −6.9, 같은 자리 −6.9
  - 귀별 대역을 2.5–3.5 kHz로: −6.4
  - 페이드 3–5 kHz: −6.8
  - 페이드 4–7 kHz: −6.7
  - 귀별 λ 0.3: −6.7
  - 귀별 λ 3: −6.8
- 정면 위치만 보면 잰 자리 그대로는 −7.0 → −8.0으로 깊어지지만, 다시 앉으면 얕아집니다.
- 2.5–3.5 kHz에서 사이드 이득을 ±1.5/±3 dB, 위상을 ±20/±40° 비틀어도 지금(0, 0)이 가장 좋습니다. +1.5~+3 dB는 23:24, 03:11 자리를 0.4–1.2 dB 깊게 하지만 15:17, 15:48 자리를 그만큼 얕게 해서 평균은 −6.8입니다.
- 세 측정을 합친 필터도 −6.6입니다.
- 3 kHz에서 머리가 옆으로 2 cm 움직이면 크로스토크 위상이 약 55° 틀어집니다. 그래서 고정 필터는 이 대역에서 다시 앉을 때마다 −6~−8 dB에서 막힙니다. 잰 자리 그대로면 BACCH 방식이 −14~−16 dB입니다.
- zBACCH2의 03:11 자리 −10.6 dB는 그 자리 귀와 우연히 잘 맞은 것으로 봅니다. 같은 필터가 다른 자리에서는 7번과 같거나 얕습니다. 그래서 바꾼 것은 없습니다.

**음색 보정 (2026-12-18, 머리 모델 9번, 시험. 2026-12-19에 제거)**: 음색 보정 옵션은 제거했습니다. 저장된 설정이 음색 보정(3번)이면 EQ만 뺀 같은 필터(2번)로 읽습니다. 아래는 기록입니다. XTC를 켜고 끄며 비교할 때 넓은 음원·잔향이 약간 어둡게 들리는 현상을 네 측정으로 계산해 확인했습니다. 한 측정으로 만든 필터를 다른 세 측정의 정면 자리에서 매긴 열두 경우, 귀에서 XTC 끈 것과의 차이(dB)입니다.

| 7번, XTC 끈 것 대비 | 60–150 | 150–400 | 400–1k | 1–2.5k | 2.5–5k | 5k 위 |
|---|---|---|---|---|---|---|
| 센터(보컬 등 모노) | 0 | 0 | 0 | 0 | 0 | 0 |
| 사이드가 센터보다 10 dB 작은 음악 | +0.3 | +0.4 | +0.1 | −0.8 | −0.2 | 0 |
| 사이드 −6 dB(넓은 믹스) | +0.6 | +0.8 | +0.2 | −1.5 | −0.5 | 0 |
| 잔향(L, R 무관) | +1.9 | +2.2 | +0.7 | −2.9 | −1.1 | −0.1 |
| 완벽한 XTC, 잔향 | +2.8 | +2.1 | +0.9 | −2.6 | +0.2 | +0.2 |
| zBACCH2, 사이드 −6 dB | −2.5 | −3.1 | −2.1 | +1.2 | −0.3 | +0.1 |

- 까닭: XTC는 모든 소리가 센터 소리처럼 귀에 닿게 만듭니다. 센터는 두 스피커 소리가 조금 다른 시간에 같은 귀에 닿아 저음은 겹쳐 커지고 1–2.5 kHz는 일부 상쇄됩니다. XTC를 끄면 옆 소리와 잔향은 세기로 더해져 이 골짜기가 없습니다. 완벽한 XTC도 같은 모양이므로 필터 탓이 아닙니다. zBACCH2는 반대로 얇고 밝아집니다.
- 사이드만 고치기(1–5 kHz 사이드를 최대 3 dB 올림): 1–2.5 kHz가 0.3–0.7 dB만 돌아오고 그 대역 분리도가 1 dB 나빠져서 넣지 않았습니다.
- 그래서 양쪽 출력 전체(센터와 사이드에 똑같이)에 EQ 하나를 겁니다. 두 출력에 같은 EQ라 XTC 분리도는 그대로입니다. 목표는 사이드가 센터보다 8 dB 작은 음악이 귀에서 XTC 끈 것과 같게 들리는 것입니다(`xtc::kTimbreSideDb`). 측정 파일의 정면 위치(1, 5번)에서 계산해 1/2옥타브로 다듬고 ±2.5 dB로 제한, 80 Hz 아래와 4 kHz 위에서 0으로 줄인 뒤, 로우 셸프 하나와 피킹 둘(`xtc::fitEq`)로 맞춥니다. 지연은 늘지 않습니다.
- 같은 방식으로 매긴 결과(목표 −8 dB, 60–150 / 150–400 / 400–1k / 1–2.5k / 2.5–5k Hz): EQ 자체(= 센터 변화) −0.3 / −0.4 / 0.0 / +1.3 / +0.4 / 0, 사이드 −10 dB 음악 −0.1 / −0.1 / 0.0 / +0.4 / +0.2, 사이드 −6 dB +0.3 / +0.4 / +0.1 / −0.3 / −0.1, 잔향 +1.6 / +1.7 / +0.6 / −1.7 / −0.8. 네 측정 사이 EQ 차이는 0.3 dB 이하입니다. 목표를 −10 dB로 하면 센터 +0.9, 넓은 믹스 −0.6, −6 dB로 하면 센터 +1.7, 넓은 믹스 +0.1(1–2.5 kHz)이었습니다.
- 대가: 센터(보컬)가 1–2.5 kHz에서 약 1.3 dB 밝아지고 저음이 0.3–0.4 dB 줄어듭니다. 잔향이 많은 소리는 여전히 조금 어둡습니다.

**메뉴 정리 (2026-12-18)**: 메뉴를 내 귀 측정 필터로만 줄였습니다(처음 네 가지, 음색 보정을 지운 2026-12-19에 세 가지, 정밀 필터를 넣은 2026-12-20부터 네 가지, 이후 단일 최적 엔진으로 통합). 파라미터 이름도 Head Model(`head`)에서 Ear Filter(`ears`)로 바꿨습니다.
- 지운 것: 블렌드, SADIE 원래 크기, 대형 머리 모델, BACCH 방식 ±3 / ±6 dB, BACCH 방식 ±6 dB 저음 ±12 dB. 플러그인에 넣어 두던 SADIE 데이터(약 1 MB)도 뺐습니다.
- 측정 파일이 없을 때: 예전에는 블렌드로 XTC를 했지만, 이제는 XTC를 끄고 지연(9.5 ms)만 겁니다. 패널 맨 위와 그래프에 "내 귀 측정 파일이 없어 XTC 꺼짐"이 나옵니다.
- 예전 저장 상태(config.txt의 ClearXTC 설정)는 가장 가까운 선택으로 읽습니다(`kOldHeadToEars`). 출력 등 다른 값은 그대로입니다.

| 예전 Head Model | 새 Ear Filter |
|---|---|
| 0 블렌드, 1 SADIE 원래 크기, 2 대형 머리 모델, 3 내 귀 측정값, 5 BACCH 방식 (±3) | 0 사이드 ±3 dB |
| 4 사이드 ±6 dB, 6 BACCH 방식 ±6 dB | 1 사이드 ±6 dB |
| 7 사이드 ±6 dB 저음 ±12 dB, 8 BACCH 방식 ±6 dB 저음 ±12 dB, 9 음색 보정 | 2 사이드 ±6 dB, 저음 ±12 dB |

- 예전 7번(출력 −6 dB 등) 저장 상태는 2번으로 대응되어 소리가 유지됩니다.
- BACCH 방식(정면 자세 하나에 딱 맞춘 필터)은 잰 자리 그대로 앉을 때만 깊었고, 다시 앉으면 내 귀 측정값보다 얕았습니다(위 "BACCH 방식 선택지").

**정밀 필터 (2026-12-20, 시험)**: XTC 논문을 조사한 뒤 필터 3번을 더했고, 같은 날 다회 측정 결합 방식으로 발전시켰습니다(`Params::finePerEar`, `fitPooled`).
- 2번은 1/6옥타브로 뭉갠 좌우 비율로 만들어서 방 반사를 따라가지 못합니다. 3번은 귀에서 잰 응답 그대로에 두 스피커 필터를 최소제곱으로 맞춥니다(1/24옥타브, 2048탭). 한도(±6 dB, 저음 ±12 dB)와 지연은 2번과 같고 센터는 그대로 지나갑니다.
- **측정 여러 번을 합칩니다.** 한 번 잰 값의 세밀한 모양은 몇 분은 맞아도 몇 시간 뒤에는 어긋납니다. 여러 번에 공통인 모양만 남기면 덜 어긋납니다. [이 측정값 쓰기]를 누르면 같은 배치의 이전 측정(정면 자세)이 측정 파일 안에 함께 남습니다(새것 포함 최대 5회, `meas::mergeSittings`). 0–2번은 최신 측정만 쓰며 소리가 전과 완전히 같습니다. **2026-12-24에 뺐습니다**(맨 위 참고).
- 스피커나 흡음재를 옮긴 뒤 재면 이전 측정은 저절로 빠집니다. 응답이 닮은 정도(300 Hz–3 kHz)가 0.8보다 낮으면 다른 배치로 봅니다. 이 방에서 같은 배치는 0.85–0.99, 다른 배치는 0.59–0.72였습니다. 다른 배치를 섞으면 크게 나빠집니다(0.4–2.5 kHz −24/−14/−13 → −16/−11/−8 dB).
- 2.5 kHz 위에서는 세밀한 모양이 몇 시간 뒤에 맞지 않아, 1/3옥타브로 맞춘 값 쪽으로 당깁니다(`kFinePull`).
- 정면 크로스토크(만들 때 쓰지 않은 측정에 적용, 빌드한 플러그인의 실제 출력, 중간값 평균, dB):

| | 125–400 | 400–1k | 1–1.6k | 1.6–2.5k | 2.5–3.5k | 3.5–5k Hz |
|---|---|---|---|---|---|---|
| 새 배치(10–30분 간격) XTC 끔 | −4.0 | −4.6 | −4.1 | −8.2 | −6.4 | −7.1 |
| 2번 | −17.8 | −16.0 | −7.0 | −8.6 | −6.3 | −4.7 |
| 3번 첫 판 | −21.0 | −18.8 | −9.8 | −10.3 | −7.9 | −7.4 |
| 3번, 측정 1회 | −21.8 | −23.8 | −14.8 | −12.9 | −8.9 | −8.7 |
| 3번, 측정 2회 합침 | −22.7 | −24.5 | −15.5 | −13.7 | −9.3 | −8.8 |
| 예전 배치(몇 시간 간격, 닮은 측정끼리) 2번 | −14.5 | −14.8 | −13.1 | −9.7 | −7.4 | −5.9 |
| 3번 | −15.4 | −16.4 | −13.6 | −11.0 | −6.2 | −6.2 |

- 몇 시간 간격에서는 2.5 kHz까지 약 1 dB 깊고 2.5–3.5 kHz는 1 dB 얕습니다. 며칠 간격은 아직 확인하지 못했습니다. 그사이 무언가 움직였고 측정이 1회뿐이면 1 kHz 위가 2번보다 1–2 dB 얕을 수 있습니다.
- 고개를 돌리면 3.5–5 kHz가 2번보다 2 dB 얕습니다(−7.6 → −5.3). 귀에서 사이드 소리의 크기는 2번과 2 dB 안쪽으로 다르고 울퉁불퉁함은 같습니다(3.6 / 3.7 dB). 사이드 최대 이득은 10.3 → 12.1 dB입니다.
- 사이드가 센터보다 6 dB 작은 음악에서 2번과 3번의 차이 소리는 1 kHz 위에서 음악보다 12–13 dB 작습니다(첫 판은 13–16 dB). 좌우로 넓은 소리일수록 차이가 큽니다.
- 정밀 필터일 때 패널 그래프는 합친 측정들의 정면 응답(150 ms 측정이 있으면 100 ms 창, 없으면 6 ms 창)으로 그립니다(1/6옥타브 에너지). 다른 필터처럼 다섯 자세의 뭉갠 비율로 그리면 실제로는 줄어든 곳이 0 dB 위로 튀어 보였습니다.
- **방 반사까지 맞추는 긴 필터 (2026-12-20, 2차 개선 `LF02`)**: 측정 분석이 기존 6 ms 응답(`XTCH`) 뒤에 정면 자세의 150 ms 응답(`XTCL`, 8192탭)과 기본 설정으로 미리 계산한 정밀 필터 스펙트럼(`XTCF`)을 함께 붙입니다. 0–2번 필터는 앞의 6 ms `XTCH`만 읽어 출력이 비트 단위로 전과 같습니다(`0.00e+00`). 3번은 4096탭(85 ms, 지연 9.5 ms와 센터 순수 지연 통과는 그대로)으로 늘리고, 실측 회차 간 시간-주파수 결맞음 분석과 학술 음향 문헌(평탄 스피커 엔벨로프 제한, Hatziantoniou 주파수 의존 시간창, Parodi & Rubak 방 반사 XTC, 역방향 차폐 기반 프리링잉 제어)을 참고해 네 가지를 독자 설계했습니다. (1) **3대역 2차원 시간-주파수 선행음 가중치**: 60–380 Hz 저역 정재파는 65 ms까지 높은 결맞음을 유지하므로 긴 시정수(30 ms, 바닥 0.50)로 지우고, 380–1500 Hz 중역은 초기·중기 반사 위주(12 ms, 바닥 0.20), 1.5–2.75 kHz 중고역은 직접음과 1차 벽 반사(6 ms까지 1.0, 이후 시정수 4.5 ms로 감쇠)만 맞춘 뒤 1.95–2.75 kHz에서 6 ms 기반 맞춤(평활 당김 2.2–3.0 kHz)으로 넘깁니다. (2) **결합형 2×2 환형 엔벨로프 투영**: 한쪽 스피커가 상·하한에 걸릴 때 반대쪽 스피커 이득·위상을 감쇠 야코비 반복으로 다시 풀어 비대칭 손실을 줄입니다. (3) **시간-주파수 교대 투영(ADMM 10회)**: 시간 영역 최소제곱과 주파수 영역 엔벨로프 제한을 동시에 만족시켜 사후 절단 손실과 귀에서의 사이드 거칠기를 줄입니다(`1.83 → 1.63 dB`). (4) **역방향 차폐 기반 프리링잉 억제**: 주 지연 봉우리 1.5 ms 이전 탭에 벌점을 주어 과도 응답 번짐(프리링잉)을 낮춥니다(`−11.8 → −12.6 dB`). 빌드된 VST3 실제 출력(새 방 2회 합침 → 처음 보는 3회째 귀 도달 창 평가, 125–400 / 400–1k / 1–1.6k / 1.6–2.5k / 2.5–3.5k / 3.5–5k Hz)에서 원래 2048탭 정밀 필터 → 1차 긴 필터 → 2차 긴 필터 기준 **0–100 ms 전체 방 응답**이 `−7.2 / −9.8 / −8.2 / −6.8 / −4.5 / −4.7` → `−12.5 / −16.1 / −10.9 / −6.8 / −4.5 / −4.7` → **`−13.9 / −16.4 / −11.5 / −7.8 / −4.6 / −4.7 dB`**로 전 대역 깊어졌고, **0–2.5 ms 직접음**(`1.6–2.5 kHz −14.1 → −16.5 dB`)과 **0–6 ms 초기 반사**(`1.6–2.5 kHz −12.8 → −14.3 dB`, `400–1k −23.1 → −23.4 dB`), 몇 시간 간격 예전 방 측정(`0–6 ms 400–1k −16.6 → −17.5 dB`, `0–100 ms 125–400 Hz −8.8 → −9.3 dB`, `1.6–2.5 kHz −4.1 → −4.8 dB`)에서도 고루 개선되었습니다.
- **단일 엔진 통합(`실측 방 반사 상쇄`) 및 v4 정밀 버그 수정 (2026-12-20, `LF03`)**: 하위 3개 필터 모드를 제거하고 4096탭 85 ms 2×2 방 반사 상쇄 엔진 하나만 남겼으며, 이름을 기능을 바로 드러내는 **`실측 방 반사 상쇄`**로 바꿨습니다. 함께 수정한 버그: (1) `Editor.exe`처럼 `prepareToPlay`를 부르지 않는 GUI 호스트에서 그래프가 비고 `구형 대칭 파일`로 잘못 뜨던 문제 수정, (2) 공유 메모리 브리지의 오디오/디자이너 스레드 동시 쓰기 경합 및 유휴 인스턴스 덮어쓰기 방지, (3) `[출력 점검]` 루프백 검증의 0.24초 배경음 사전 감지·무앨리어싱 전 구간 선형 디컨볼루션·비대칭 필터에서도 성립하는 정확한 센터 합(`hLL+hLR`, `hRL+hRR`) 검증, (4) `realiseBase`의 3.5–6 kHz 선형 복소 혼합으로 5.2 kHz에 생기던 −6 dB 상쇄 노치와 깁스 초과를 로그-코사인 극좌표 페이드(`LF03`)로 제거, (5) 큰 호스트 블록(`n > maxBlock`) 및 음수 출력 음량에서도 센터·사이드·XTC 상쇄파 미터가 동일한 출력 dBFS 기준으로 정확히 계산되도록 통일하고 리미터 감쇠를 초당 15 dB로 고정, (6) `[귀 측정]` 화면 열림 시 하부 위젯 격리 및 측정 중 상단 점검·체감음 버튼 보호, (7) `[좌·우 체감음]`에서 순음 화음을 빼고 광대역 핑크 노이즈만 사용.
- 명령줄에서는 `xtc_measure compare <새 측정.xtch> <쓰던 측정.xtch>`가 두 필터의 나뉨을 견주고, `xtc_measure apply <새 측정.xtch> <쓰던 측정.xtch> --file <결과.xtch>`가 `이 측정값 쓰기`와 같은 일을 합니다(2026-12-24까지는 `merge`로 합쳤습니다).
- 저장값 3은 2026-12-18~19에 음색 보정이었습니다. 이제 정밀 필터로 읽습니다.
- 설계 테스트가 2026-12-18부터 인자 없이 돌리면 측정 데이터 없이 일부만 검사하고도 통과라고 나왔습니다(기본 경로가 빔). 기본 경로를 되살렸고, 데이터를 못 읽으면 실패로 처리합니다.

## 설치 / 빌드
```bash
powershell -ExecutionPolicy Bypass -File install.ps1
```
`-System` 옵션을 주면 `C:\Program Files\Common Files\VST3`에 설치합니다(관리자 권한 필요).

**Equalizer APO-XT(사용자 폴더 설치)**: Equalizer APO 편집기를 닫고 `deploy_eqapo.ps1`을 실행합니다(관리자 권한 불필요).
- 소리는 Windows 오디오 엔진(audiodg.exe, LOCAL SERVICE 계정) 안의 LucidField가 처리합니다. 이 계정은 Equalizer APO의 폴더만 읽을 수 있어서, 설정 폴더(`config.txt`가 있는 곳)의 `VST3` 안에 설치합니다.
  - 예전에는 설치 폴더의 `VST3`에 넣었지만, Equalizer APO-XT는 업데이트할 때마다 설치 폴더를 통째로 바꿉니다. 설정 폴더는 업데이트가 건드리지 않습니다.
- 오디오 엔진이 이전 파일을 잡고 있기 때문에, 매번 새 이름의 폴더(`LucidField-날짜-시간.vst3`)에 설치합니다.
  그다음 config.txt의 LucidField(또는 구 ClearXTC) 줄 경로를 새 파일의 전체 경로로 바꾸고(설정값과 켜짐/꺼짐은 유지, 백업 `config.txt.bak-날짜-시간`), 안 쓰는 예전 폴더를 지웁니다.
- 일반 Equalizer APO(Program Files 설치)용: `install_eqapo.ps1`(관리자 권한 필요, Windows 오디오를 약 2초 멈춤).
- **출력 장치**: 기본은 제한이 없어서, Equalizer APO가 걸린 모든 출력 장치에 LucidField가 적용됩니다.
  - 한 장치에서만 켜려면 config.txt에서 LucidField 줄 앞에 `Device: 장치 이름`(예: `Device: Speakers`), 뒤에 `Device: all`을 둡니다.
  - 장치 ID(GUID) 대신 이름으로 맞추는 편이 낫습니다. Windows는 드라이버 업데이트 뒤 같은 오디오 장치를 새 ID로 다시 등록할 수 있기 때문입니다.

**실제 출력 검수**: `build\Release\loopback_check.exe`는 작은 테스트 잡음(−26 dBFS, 약 6초)을 왼쪽만, 오른쪽만 재생합니다.
크기는 `loopback_check.exe -20`처럼 정하고(−60에서 −3 dBFS까지), 모르는 말을 적으면 소리를 내지 않고 사용법만 보여 줍니다.
동시에 Windows 출력 신호를 루프백으로 녹음해서 세 가지를 확인합니다.
- XTC가 실제 출력에 걸리는지(반대 채널 상쇄 신호)
- 센터(L+R)가 지연만 되고 그대로 나가는지(측정 바닥 약 −66 dB)
- 좌우 처리가 같은지
마이크가 아니라 PC가 내보내는 디지털 신호를 검사하는 것이므로, PC 이후 장치(외부 DAC·앰프 등)와 방 안의 소리는 범위 밖입니다.
- 기본 출력 장치를 검사합니다. 다른 장치를 검사하려면 환경 변수 `CLEARXTC_DEVICE`에 장치 ID 일부를 넣습니다(예: `1a2b3c4d` = 스피커).
- `loopback_check.exe --monitor 30`: 테스트 소리 없이 지금 재생 중인 소리를 30초 녹음해서, 출력이 리미터 상한(−0.3 dBFS)에 붙는 시간 비율을 셉니다.
- 기본으로 3초 동안 들리지 않는 −70 dBFS 신호를 먼저 내서 오디오 엔진을 깨운 뒤 측정합니다. `--cold`를 주면 이 과정을 건너뜁니다.
- `loopback_check.exe --glitch 8`: 997 Hz 연속음(센터)을 8초 재생·녹음해서, 10 ms 구간마다 끊김·찌그러짐·시간 점프를 찾습니다.
  2026-11-25 측정 결과, Equalizer APO가 config.txt를 다시 읽으면 ClearXTC가 켜진 경우에만 10 ms 구간 하나에 작은 틱(레벨 −1.1 dB, 왜곡 19%)이 생겼습니다.
  새 플러그인 인스턴스가 빈 지연선(5.5 ms)으로 시작하기 때문이라 설정을 바꿀 때만 생기고, 재생 중에는 없습니다.
  플러그인 생성과 준비에 약 0.27초가 걸리지만 소리를 끊지는 않습니다(Equalizer APO가 오디오 스레드 밖에서 처리).

빌드할 때는 경로 길이 제한 때문에 짧은 경로(또는 `subst`)를 쓰세요.
```bash
cmake -B build -G "Visual Studio 17 2022" -A x64
```
```bash
cmake --build build --config Release --parallel
```
```bash
build\Release\xtc_design_test.exe data\sadie_hrir.xtch
```
```bash
build\processor_test_artefacts\Release\processor_test.exe
```
`processor_test`는 실제 플러그인 코드를 호스트 없이 돌려서 다음을 확인합니다(44.1/48/96 kHz).
- 시작 직후 출력, 지연, 센터 그대로 통과, 사이드 필터 범위
- 큰 블록, 바이패스 해제, 샘플레이트 변경
- 재생 중 설정 변경, 극단값, 설정 복원
HRTF 데이터 다시 만들기(테스트·도구용, 플러그인에는 안 들어감): SADIE II 피험자 zip을 한 폴더에 모은 뒤 `sadie_extract <폴더> data\sadie_hrir.xtch`를 실행합니다.

## 고도화 확장 기능 (2026-12-20 추가)
- **큰 음악에서 전체가 눌리는 것을 1 dB 안으로** (`Source/Limiter.h`, `Source/XtcDesign.h`의 `addedBassFilter`, 2026-12-23): XTC는 옆 소리의 100–300 Hz를 최대 12 dB 키웁니다. 큰 음악이 리미터에 닿는 까닭이 이것인데, 예전에는 그때마다 목소리와 기타까지 전체가 출렁였습니다. 이제 전체는 1 dB까지만 낮추고, 더 넘치는 만큼은 넘친 스피커에서 XTC가 더한 저음만 잠깐 덜어 냅니다. 크게 누른 완성본을 출력 −3 dB로 틀 때 전체가 눌리는 양이 최대 3.7 → 1.0 dB, 1 dB 넘게 눌린 시간이 45 → 3%입니다(평균은 1.1 → 0.8 dB, 실제 플러그인으로 잼). 한계 아래에서는 비트 단위로 투명하고 지연은 늘지 않습니다. 저음에서 다 덜어 내면 전체는 안 눌리지만 옆 자리에서 좌우 나뉨이 1–2 dB 줄어서, 예전보다 줄지 않는 몫으로 나눴습니다(측정 자리 여섯, 100 Hz–1 kHz, 계산. 옆 소리로 낸 45 Hz 한 음만 있을 때는 예외로 최대 0.8 dB 줍니다). 대신 넘치는 동안 저음의 크기는 예전보다 빠르게 움직입니다.
- **원스톱 2차 폐루프 잔차 보정(`XTCR`)** (`Source/ClosedLoop.h`, `v1.11.0` 정식 통합): 초기 단일 스윕 버전(2026-12-24)은 일반화 이득이 없어 잠시 제외했다가, 교차검증 게이트·가역 잔차 구조(`XTCR`, 원복 가능)와 14.9초 고속 시퀀스를 도입해 USB 직결 `[정밀 측정]`/`[빠른 정면]`에 자동 통합했습니다.
- **120 Hz 광학 헤드트래킹 및 추가 지연 0 ms 무착색 다점 동적 XTC** (`tools/xtc_tracker.cpp`, `Source/HeadTrackBridge.h`, `Source/DynamicConvolver.h`, 2026-12-21): 외부 DLL 없이 Windows 기본 Media Foundation(`IMF2DBuffer` 지원) + `Windows.Media.FaceAnalysis` + 5점 서브픽셀 ZNCC 광학 추적기로 최대 120 Hz에서 청취자 4차원 자세(`가로 x cm · 높이 y cm · 앞뒤 z cm · 고개 회전 yaw°`)를 추정하고, 공유 메모리 시퀀스 락으로 `audiodg.exe` 오디오 엔진에 락프리로 전달합니다(트래킹 또는 자동 업데이트를 켜면 재부팅 후에도 동작하도록 현재 사용자 로그인 자동 실행 `HKCU\...\Run\LucidField Tracker`가 등록됩니다). 오디오 스레드는 기존 9.5 ms 지연을 전혀 늘리지 않고(리미터 미리보기 예산 안의 16샘플을 공유해 추가 지연 0 ms), **32탭 카이저 창 싱크(Windowed-Sinc) 다상 분수 지연 추적기**(`SpeakerWavefrontTracker`, 20 Hz–16 kHz 전 소수 지연 진폭 편차 ±0.01 dB 이내 + 도플러 방지 속도 제한)와 2단계 무지연 분할 컨볼버(`DynamicSideConvolver`, SSE2 벡터화 + 락프리 포즈 뱅크)로 센터 음색 흔들림 없이 다점 8192탭(171 ms) 필터를 실시간 보간합니다.
- **8자세 다점 인이어 측정(`XTPM`) · 음향 자기 보정 · 무틱 후보 미리듣기** (`Source/Measure.h`, `Source/MeasurePanel.cpp`, 2026-12-21): `8자세` 측정(정면 2회, 좌·우 고개 회전, 상체 앞숙임, 좌·우 자리 이동, 책상 자세, 약 1분 50초) 시 정면 기준 필터 성능을 깎지 않고 분리 보존하면서 6구역 오프센터 전달함수 역필터(`XTPM` 트레일러)를 함께 생성하며, 양 귀 도달 시간차로 각 구역의 실제 이동 거리(`cm`)와 회전 각도(`°`) 및 주요 반사음 시간대를 자동 진단합니다. `빠른 정면`(약 25초, 시작 전에 기다리는 15초는 따로)과 예전 5자세, 7자세 녹음도 `녹음 파일 열기`로 자동 판별하고, 적용 전 현재 필터와 새 후보를 끊김 없이 비교하는 `미리 듣기`를 지원합니다.
- **귀로 영점 맞추기** (`Source/EarAim.h`, `Source/EarAimPanel.cpp`, `tests/ear_aim_test.cpp`, 2026-12-22): 웹캠은 머리가 얼마나 움직였는지는 알지만 필터에 맞는 자리가 어디인지는 모릅니다. 헤드트래킹을 켜고 `위치`의 `귀로 맞추기`를 누르고 평소처럼 앉아 두 소리 중 어느 쪽이 더 떨리는지 답하면(보통 16번, 1분 남짓) 그 자리를 계산해 웹캠 영점에 넣습니다. 한 번만 하면 됩니다.
  - 원리: 한 채널에는 배음 묶음을, 다른 채널에는 4 Hz 높은 같은 묶음을 필터에 통과시켜 틉니다. 다 지우지 못한 크로스토크가 짝을 만나면 4 Hz로 떨립니다. 오른쪽 스피커를 60 μs 이르게 한 소리와 늦게 한 소리가 똑같이 떨리는 지연이 지금 머리에 필요한 지연입니다.
  - 답이 엇갈리거나 중간에 그만두면 예전 영점을 그대로 둡니다. 좌우 위치만 맞춥니다(앞뒤와 고개 각도는 앉은 자세가 0).
  - 확인한 것은 계산뿐입니다. 실제 녹음 11개를 서로 엇갈린 30개 조합과 가상 청취자로 계산하면 어긋남이 35 μs에서 14 μs(rms)로 줄고, 1–3.5 kHz 직접음(1 ms) 크로스토크가 평균 −11.9 dB에서 −13.4 dB로, 많이 벗어난 자리(60–90 μs)에서는 4–6 dB 낮아집니다. 방 반사까지 60 ms를 모두 세면 차이는 0.2 dB뿐입니다. 실제 사람 귀와 실제 웹캠으로는 아직 확인하지 않았습니다.
- **위에서 본 머리의 자리** (`Source/PluginEditor.cpp`, `Source/Look.h`, 2026-12-21, 2026-12-24에 새로 그림): `위치`는 잰 자리에 견준 지금 머리의 자리와 방향을 실제와 같은 비율로 보여 줍니다. `카메라`는 웹캠 그림과 웹캠 고르기, 좌우 반전입니다. 웹캠까지의 거리는 얼굴 크기로 저절로 압니다.

## 출처 / 라이선스
- **LucidField (구 ClearXTC) 소스코드**: 개인 연구·학습용으로 작성된 오픈소스 프로젝트이며 **MIT 라이선스**([LICENSE](LICENSE))입니다(특허 법률 검토는 별도로 수행하지 않았습니다). 2026-12-25 전의 판은 AGPL-3.0-or-later로 배포했습니다.
- **빌드한 플러그인을 나눠 줄 때**: 빌드할 때 내려받는 JUCE 8(AGPLv3 또는 JUCE 상용 라이선스)과 그 안의 Steinberg VST3 SDK(GPLv3 또는 Steinberg 라이선스)의 조건도 따라야 합니다. 둘을 오픈소스 조건으로 쓰면 빌드한 플러그인 전체가 AGPLv3를 따릅니다. 함께 쓰는 것들은 [THIRD_PARTY.md](THIRD_PARTY.md)에 모았습니다.
- **SADIE II Database**, University of York — **Apache License 2.0** ([data/SADIE_II_LICENSE.txt](data/SADIE_II_LICENSE.txt)). 2026-12-18부터 테스트와 도구에만 씁니다.
  "All measurements are Copyright University of York." 원본 데이터셋 인용 필요: https://www.york.ac.uk/sadie-project/database.html
- 구형 모델 반지름: Algazi, Avendano & Duda (2001). 머리 그림자: Brown & Duda (1998).
