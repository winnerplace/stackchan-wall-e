# StackChan 궤도 로봇 v1

M5Stack StackChan(K151)을 몸통으로 쓰는 작은 궤도 로봇 베이스입니다. 4족 보행 베이스인 [Stackchan Strider](https://github.com/Yeq6X/stackchan-strider)의 구동 원리를 가져와, 다리 대신 좌우 삼각 링크 궤도를 돌립니다.

- 조립 설명서: https://winnerplace.github.io/stackchan-wall-e/
- 3D 미리보기: https://winnerplace.github.io/stackchan-wall-e/viewer.html

## 동작 원리

요크 팔의 패드가 StackChan 머리를 좌우에서 잡고 있으므로, 목(요) 서보를 돌리면 머리 대신 받침대와 턴테이블이 돕니다. 턴테이블 아랫면의 크라운 기어 46T가 가로축의 피니언 12T를 3.83배 빠르게 돌리고, 가로축 양 끝의 스퍼 16T가 뒤 바퀴축의 스퍼 16T를 1:1로 돌립니다. 뒤 구동 스프로킷(9홈)이 위 아이들러(7홈)와 앞 아이들러(6홈)를 감은 링크 궤도를 돌립니다. 턴테이블이 한 바퀴 돌 때 궤도는 약 207 mm 나아갑니다.

## 출력

| 파일 | 내용 |
|---|---|
| `print/stackchan_wall_e_v1.3mf` | Bambu Studio 프로젝트. 플레이트 3개, 필라멘트 3색 |
| `print/stl/*.stl` | 부품별 STL. 파일 이름 끝의 `_xN`이 출력 수량 |
| `print/plates.json` | 플레이트별 부품 구성 |
| `print/check_summary.json` | 간섭, 기어 물림, 궤도 물림 검사 결과 |

### Bambu Studio 프로젝트

- 프린터 설정은 Bambu Lab A1 mini 0.4 mm 노즐, PLA Basic 기준입니다. 180 mm 베드에 맞춰 배치했으므로 다른 Bambu 프린터에서도 그대로 열립니다. 프린터를 바꾸면 Bambu Studio에서 배치를 다시 정렬해 주십시오.
- 레이어 높이는 0.16 mm, 첫 층 퍼짐 보정(elephant foot compensation)은 0.15 mm입니다. 턴테이블은 크라운 이끝이 베드에 닿는 방향이라 이 보정이 꺼져 있으면 이끝 틈새가 줄어듭니다.
- 부품별 설정을 미리 넣어 두었습니다.
  - 턴테이블과 데크: 트리 서포트, 베드에서만
  - 기어, 스프로킷: 벽 4개, 채움 40%
  - 육각축: 벽 4개, 채움 100%
  - 허브 일체형 스퍼: 브림 5 mm

| 플레이트 | 필라멘트 | 부품 |
|---|---|---|
| Frame | 1번(어두운 회색) | 데크, 측판 L/R, 바깥 지지판 2, 궤도 링크 56 |
| Accent | 2번(빨강) | 턴테이블, 피니언, 스퍼 3, 허브 일체형 스퍼, 스프로킷 2, 아이들러 4 |
| Shafts + clips | 3번(밝은 회색) | 요크 팔 2, 가로 육각축, 뒤 샤프트 2, C클립 12 |

C클립은 탄성이 필요하므로 3번 슬롯에 PETG를 넣는 편이 좋습니다.

### 출력하지 않는 부품

- 궤도 핀 56개: Ø1.75 mm PLA 필라멘트를 12 mm로 잘라 씁니다.
- StackChan(M5Stack 제품판) 1대.

나사, 베어링, 접착제는 쓰지 않습니다.

### 공차

공차는 0.4 mm 노즐 가정용 FDM 기준입니다. 출력 대행(SLA, MJF)에 맡길 때는 업체의 권장 틈새가 이보다 크므로 그대로 주문하지 마십시오.

## 다시 만들기

모델은 Python 스크립트로 생성합니다. Strider 저장소의 설계 모듈을 쓰므로 서브모듈과 함께 받습니다.

```bash
git clone --recursive https://github.com/winnerplace/stackchan-wall-e
cd stackchan-wall-e/vendor/stackchan-strider
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

`vendor/stackchan-strider`에서 아래 순서로 실행합니다.

```bash
.venv/bin/python ../../model/crown.py --strider . --out ../../build
```

```bash
.venv/bin/python ../../model/viewer/export_viewer_v4.py --strider . --tracks ../../model --build ../../build --kr-exporter ../../model/viewer/export_viewer_kr.py --out ../../docs/viewer.html
```

```bash
.venv/bin/python ../../model/guide/export_guide_v4.py --strider . --tracks ../../model --build ../../build --kr-exporter ../../model/viewer/export_viewer_kr.py --out ../../docs/index.html
```

```bash
.venv/bin/python ../../model/bambu/build_bambu.py --strider . --stl ../../build/stl --out ../../print/stackchan_wall_e_v1.3mf
```

`crown.py`는 부품 STL과 함께 간섭, 기어 물림, 궤도 물림 검사를 돌리고 결과를 `build/summary.json`에 씁니다.

## 라이선스

MIT 라이선스입니다. 구동 구조와 설계 모듈, C클립 형상은 Yeq6X의 [Stackchan Strider](https://github.com/Yeq6X/stackchan-strider)(MIT)를 바탕으로 합니다. Strider의 라이선스 전문은 `vendor/stackchan-strider/LICENSE`에 있습니다.
