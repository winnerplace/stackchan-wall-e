import argparse
import base64
import json
import re
import sys
from pathlib import Path

import numpy as np
import trimesh

parser = argparse.ArgumentParser()
parser.add_argument("--strider", required=True)
parser.add_argument("--shell-body", required=True)
parser.add_argument("--shell-floor", required=True)
parser.add_argument("--sim", nargs="+", required=True)
parser.add_argument("--out", required=True)
args = parser.parse_args()

sys.path.insert(0, str(Path(args.strider) / "walker"))
import export_viewer as ev  # noqa: E402

PART_LABELS = {
    "side_plate": "측판", "deck": "데크", "yoke": "요크(카라 + 이어패드)", "gear_table": "턴테이블 기어",
    "socket_frame": "소켓 프레임", "pinion": "피니언", "shaft": "육각 샤프트", "sleeve": "슬리브", "crank": "크랭크",
    "clip": "C클립", "link_j": "링크 1(j: C–D)", "link_k": "링크 2(k: C–F)", "link_c": "링크 3(c: B–F)",
    "link_f": "링크 4(f: E–G)", "tri_upper": "위 삼각판", "tri_lower": "아래 삼각판(발)", "sc_base": "StackChan 받침대",
    "sc_servo": "StackChan 서보부", "sc_head": "StackChan 머리 셸", "sc_core": "CoreS3 본체", "sc_face": "CoreS3 전면 유리",
    "sc_eyes": "StackChan 얼굴", "sc_camera": "카메라 창", "sc_leds": "도광 바",
}

DATA_TEXT = {
    "歯数(ターンテーブル:ピニオン)": "잇수(턴테이블:피니언)",
    "モジュール(外端)": "모듈(바깥 끝)",
    "2.00 mm(両歯車とも同じ諸元から生成)": "2.00 mm(두 기어 모두 같은 제원으로 생성)",
    "ピッチ円錐半角の和 = 軸角": "피치 원뿔 반각의 합 = 축각",
    "歯の向き": "이 방향",
    "ピッチ円錐半角 45°(下向き45°の歯で回転軸を90°変換)": "피치 원뿔 반각 45°(아래로 45° 기운 이로 회전축을 90° 바꿈)",
    "円錐距離 R / 歯幅 b": "원뿔 거리 R / 이 폭 b",
    "切り下げ(仮想歯数)": "언더컷(가상 잇수)",
    "かみあい率(仮想平歯車)": "물림률(가상 평기어)",
    "設計位置": "설계 위치",
    "ピニオンが軸方向に 0.4 mm 奥へずれた場合(組立ガタの上限)": "피니언이 축 방향으로 0.4 mm 안쪽으로 밀린 경우(조립 유격 상한)",
    "ピニオンが軸方向に 0.4 mm 手前へずれた場合": "피니언이 축 방향으로 0.4 mm 바깥쪽으로 밀린 경우",
    "ターンテーブルが 0.6 mm 浮いた場合(カラーの上限)": "턴테이블이 0.6 mm 뜬 경우(카라 상한)",
    "クランクのピン": "크랭크 핀", "B の突起": "B 돌기", "D の突起": "D 돌기", "E の突起": "E 돌기", "G の突起": "G 돌기", "F の突起": "F 돌기",
    "ピッチ軸の位置(机面から 43 mm、ヨー軸の真上)は図面からの推定。うなずき範囲はこの仮定での値":
        "피치 축 위치(책상면에서 43 mm, 요 축 바로 위)는 도면에서 추정한 값입니다. 끄덕임 범위는 이 가정에서 구했습니다",
    "スタックチャンの重心はヨー軸から前へ 3.0 mm、土台底面から 38.0 mm と仮定": "StackChan 무게중심은 요 축에서 앞으로 3.0 mm, 받침대 바닥에서 38.0 mm로 가정",
    "印刷部品の質量は体積 × PLA 密度 × 充填率 0.55 の概算": "출력 부품 질량은 부피 × PLA 밀도 × 충전율 0.55로 어림",
    "接地姿勢は静的なつり合い。足は床で滑らないと仮定(前進量は接地足の移動量から算出)": "접지 자세는 정적 평형으로 구함. 발이 바닥에서 미끄러지지 않는다고 가정(전진량은 접지한 발의 이동량으로 계산)",
    "トルクは重心を持ち上げる仕事だけの準静的な値で、ジョイントと歯車の摩擦は含まない": "토크는 무게중심을 들어 올리는 일만 따진 준정적 값이며 관절과 기어 마찰은 넣지 않음",
    "内面を下、スタッドを上": "안쪽 면을 아래, 스터드를 위", "そのまま(ボスを上)": "그대로(보스를 위)",
    "カラーを下、イヤーパッドを上": "카라를 아래, 이어패드를 위", "円板を下、歯と軸を上": "원판을 아래, 이와 축을 위",
    "上面を下、ツメを上": "윗면을 아래, 걸쇠를 위", "背面を下、歯と筒を上": "뒷면을 아래, 이와 통을 위",
    "六角の平らな面を下にして寝かせる": "육각의 평평한 면을 아래로 눕힘", "立てる": "세움", "円板を下、ピンを上": "원판을 아래, 핀을 위",
    "寝かせる": "눕힘", "スタッドを上": "스터드를 위", "足先の幅広部を上": "발끝의 넓은 부분을 위",
}

TEMPLATE_TEXT = [
    ('<section class="stage" aria-label="3D プレビュー">', '<section class="stage" aria-label="3D 미리보기">'),
    ("<h1>Stackchan <b>Strider</b></h1>", "<h1>몸통 셸 <b>미리보기</b></h1>"),
    ("<p>首振りサーボ1個で歩く、ヤンセン機構の4脚ベース</p>", "<p>Stackchan Strider(Yeq6X, MIT) 4족 보행 베이스 위에 몸통 셸을 얹은 모습</p>"),
    ("ドラッグ: 回転 / ホイール・ピンチ: 拡大 / 右ドラッグ: 移動", "드래그: 회전 / 휠, 핀치: 확대 / 오른쪽 드래그: 이동"),
    ("3D 表示を開始できませんでした。WebGL が使えるブラウザで開いてください。", "3D 화면을 시작하지 못했습니다. WebGL을 지원하는 브라우저에서 열어 주십시오."),
    ('aria-controls="pane-drive">操作</button>', 'aria-controls="pane-drive">조작</button>'),
    ('aria-controls="pane-verify">検証</button>', 'aria-controls="pane-verify">검증</button>'),
    ('aria-controls="pane-parts">部品</button>', 'aria-controls="pane-parts">부품</button>'),
    ("<h2>歩行</h2>", "<h2>보행</h2>"),
    ('id="play">停止</button>', 'id="play">정지</button>'),
    ('aria-pressed="false">後退</button>', 'aria-pressed="false">후진</button>'),
    ("<span>回転数</span>", "<span>회전수</span>"),
    ("<span>クランク角</span>", "<span>크랭크 각</span>"),
    ("<h2>表示</h2>", "<h2>표시</h2>"),
    ('aria-label="見た目"', 'aria-label="표시 방식"'),
    ('aria-pressed="true">図面風</button>', 'aria-pressed="true">도면</button>'),
    ('aria-pressed="false">実写風</button>', 'aria-pressed="false">실사</button>'),
    ('<label><input type="checkbox" id="show-sc" checked>スタックチャン</label>',
     '<label><input type="checkbox" id="show-shell" checked>몸통 셸</label>\n          <label><input type="checkbox" id="show-sc" checked>StackChan</label>'),
    ("checked>脚</label>", "checked>다리</label>"),
    ("checked>接地姿勢の揺れ</label>", "checked>접지 자세 흔들림</label>"),
    ("checked>足先の軌跡</label>", "checked>발끝 궤적</label>"),
    ("<span>分解</span>", "<span>분해</span>"),
    ("<h2>色</h2>", "<h2>색</h2>"),
    ("<b>骨格</b><small>側板・デッキ・ソケット枠</small>", "<b>골격</b><small>측판, 데크, 소켓 프레임</small>"),
    ("<b>主役</b><small>ヨーク・三角板・歯車・クランク</small>", "<b>강조</b><small>요크, 삼각판, 기어, 크랭크</small>"),
    ("<b>つなぎ</b><small>リンク・シャフト・スリーブ</small>", "<b>연결</b><small>링크, 샤프트, 슬리브</small>"),
    ('aria-label="配色の例"', 'aria-label="배색 예시"'),
    ('id="color-copy">色コードをコピー</button>', 'id="color-copy">색 코드 복사</button>'),
    ('id="color-reset">元に戻す</button>', 'id="color-reset">되돌리기</button>'),
    ("選んだ色はこのブラウザに残ります。設計ファイルは変わりません。", "고른 색은 이 브라우저에만 저장됩니다. 설계 파일은 바뀌지 않습니다."),
    ("<h2>しくみ</h2>", "<h2>동작 원리</h2>"),
    ("スタックチャンの<strong>土台</strong>を枠にはめ、<strong>頭</strong>を左右のイヤーパッドで挟みます。首振りサーボを連続回転させると、頭は回れないので土台とターンテーブル歯車が回り、45° の傘歯車で横向きのクランク軸に伝わって4本の脚が動きます。頭は上下にはうなずけます。",
     "StackChan <strong>받침대</strong>를 소켓 프레임에 끼우고 <strong>머리</strong>를 좌우 이어패드로 잡습니다. 목 서보를 계속 돌리면 머리는 돌 수 없으므로 받침대와 턴테이블 기어가 돌고, 45° 베벨 기어가 이 회전을 가로 방향 크랭크축으로 넘겨 다리 4개가 움직입니다. 머리는 위아래로 끄덕일 수 있습니다. 몸통 셸은 고정된 요크 카라 위에 얹으므로 받침대가 돌아도 함께 돌지 않습니다."),
    ('text: ok ? "合格" : "不合格"', 'text: ok ? "통과" : "실패"'),
    ('text: all ? "全検証に合格" : "不合格の項目あり"', 'text: all ? "모든 검증 통과" : "실패한 항목 있음"'),
    ('"物理シミュレーション(MuJoCo)"', '"물리 시뮬레이션(MuJoCo)"'),
    ('"床の摩擦 0.3〜1.0 × 速度3段階 × 前進・後退で歩ける"', '"바닥 마찰 0.3~1.0 × 속도 3단계 × 전진과 후진에서 걷는다"'),
    ('" 条件</code>中、転倒 <code>"', '" 조건</code> 중 넘어짐 <code>"'),
    ('"</code>。前後の傾き最大 <code>"', '"</code>, 앞뒤 기울기 최대 <code>"'),
    ('"標準条件(摩擦 0.5、クランク約 "', '"기준 조건(마찰 0.5, 크랭크 약 "'),
    ('"速度 <code>"', '"속도 <code>"'),
    ('" mm/s</code>、<code>"', '" mm/s</code>, <code>"'),
    ('" mm/回転</code>、サーボ平均 <code>"', '" mm/회전</code>, 서보 평균 <code>"'),
    ('"条件を悪くした場合: "', '"조건을 나쁘게 한 경우: "'),
    ('" 条件中、転倒 <code>"', '" 조건 중 넘어짐 <code>"'),
    ('"</code>。前後の傾き最大 "', '"</code>, 앞뒤 기울기 최대 "'),
    ('"°、サーボ平均の最大 "', '"°, 서보 평균 최대 "'),
    ("閉リンクの4脚、歯車の拘束、サーボのトルク-速度特性、関節の摩擦を入れた剛体シミュレーションです。部品のたわみ、歯車のバックラッシュ、頭とイヤーパッドのすきまは入っていません。",
     "닫힌 링크 4족, 기어 구속, 서보의 토크-속도 특성, 관절 마찰을 넣은 강체 시뮬레이션입니다. 부품 휨, 기어 백래시, 머리와 이어패드 사이 틈은 넣지 않았습니다."),
    ('"歯車の噛み合い"', '"기어 물림"'),
    ('"干渉 <code>"', '"간섭 <code>"'),
    ('" mm³</code>、バックラッシュ <code>"', '" mm³</code>, 백래시 <code>"'),
    ('" mm</code>(半ピッチ "', '" mm</code>(반 피치 "'),
    ('"歩行1周の干渉"', '"보행 1주기 간섭"'),
    ('"干渉検出の自己診断", "部品をわざとずらして検出できることを確認"', '"간섭 검출 자가 진단", "부품을 일부러 어긋나게 놓아 검출되는지 확인"'),
    ('"全部品の干渉(スタックチャン込み)", "クランク1回転を <code>"', '"전체 부품 간섭(StackChan 포함)", "크랭크 1회전을 <code>"'),
    ('" 姿勢</code>で調べ、重なり <code>"', '" 자세</code>로 조사, 겹침 <code>"'),
    ('" 件</code>"', '" 건</code>"'),
    ('"連結していない部品の最小すきま"', '"연결되지 않은 부품의 최소 틈"'),
    ('" mm</code>(要求 "', '" mm</code>(요구 "'),
    ('"組立手順どおりに部品を差し込める", "左右の脚 <code>"', '"조립 순서대로 부품을 끼울 수 있다", "좌우 다리 <code>"'),
    ('" 操作</code>(重ねる・クリップをはめる)を 1 つずつ動かし、重なり <code>"', '" 동작</code>(겹치기, 클립 끼우기)을 하나씩 움직여 겹침 <code>"'),
    ('"抜け止め: すべての突起を C クリップで留める", "クリップの掛かり <code>"', '"빠짐 방지: 모든 돌기를 C클립으로 고정", "클립 걸림 <code>"'),
    ('" mm</code>、穴と軸のすきま 片側 <code>"', '" mm</code>, 구멍과 축 틈 한쪽 <code>"'),
    ('" mm</code>、軸方向の遊びは最大 <code>"', '" mm</code>, 축 방향 유격 최대 <code>"'),
    ('"頭の回り止め", "ヨーの遊び <code>±"', '"머리 회전 방지", "요 유격 <code>±"'),
    ('"°</code>、うなずき <code>"', '"°</code>, 끄덕임 <code>"'),
    ('join("〜") + "°</code> で干渉なし"', 'join("~") + "°</code>에서 간섭 없음"'),
    ('"ターンテーブルの浮き上がり止め", "0.3 mm は自由、1.0 mm でカラーに当たる"', '"턴테이블 들뜸 방지", "0.3 mm까지는 자유, 1.0 mm에서 카라에 닿음"'),
    ('"接地姿勢とトルク"', '"접지 자세와 토크"'),
    ('"転倒せずに歩ける", "傾き最大 <code>"', '"넘어지지 않고 걷는다", "기울기 최대 <code>"'),
    ('"°</code>(前後 "', '"°</code>(앞뒤 "'),
    ('"〜+"', '"~+"'),
    ('"°、左右 ±"', '"°, 좌우 ±"'),
    ('"°)、静的転倒角 "', '"°), 정적 전도각 "'),
    ('"°、支持脚は常に "', '"°, 지지하는 다리는 항상 "'),
    ('" 本以上"', '"개 이상"'),
    ('"サーボのトルク", "持ち上げ分のピーク <code>"', '"서보 토크", "들어 올리는 몫의 최대 <code>"'),
    ('" mN·m</code> / 定格 "', '" mN·m</code> / 정격 "'),
    ('" mN·m(摩擦は含まない)"', '" mN·m(마찰 제외)"'),
    ("静的なつり合いの計算です。4脚では足が2本同時に浮く瞬間があり、機体は3本足で支えられて前後に小さく揺れながら歩きます。",
     "정적 평형으로 계산했습니다. 4족이라 발 2개가 동시에 뜨는 순간이 있어, 기체는 발 3개로 버티며 앞뒤로 조금씩 흔들리면서 걷습니다."),
    ('"前提: "', '"가정: "'),
    ('"印刷部品"', '"출력 부품"'),
    ('"印刷 " + bom.total_printed_parts + " 個(STL " + bom.unique_stl + " 種)、購入部品 " + bom.purchased_parts + " 個。ネジ・ベアリングなし。全部品サポートなしで造形できる向きで出力しています。行を押すとその部品だけ強調します。"',
     '"Strider 출력 " + bom.total_printed_parts + "개(STL " + bom.unique_stl + "종), 구매 부품 " + bom.purchased_parts + "개. 나사와 베어링 없음. 모든 부품을 서포트 없이 출력하는 방향으로 저장했습니다. 맨 아래 두 줄이 몸통 셸입니다. 줄을 누르면 그 부품만 강조합니다."'),
    ('el("th", { text: "部品" }), el("th", { text: "個数" }), el("th", { text: "造形寸法 mm" })', 'el("th", { text: "부품" }), el("th", { text: "개수" }), el("th", { text: "출력 크기 mm" })'),
    ('["全体(幅×長さ×高さ)"', '["Strider 전체(폭×길이×높이)"'),
    ('["質量(スタックチャン込み)"', '["질량(StackChan 포함, 셸 제외)"'),
    ('["傘歯車", "m" + dm.module + " × " + dm.teeth + " 歯 1:1、45°"]', '["베벨 기어", "m" + dm.module + " × " + dm.teeth + "개 이 1:1, 45°"]'),
    ('["クランク半径"', '["크랭크 반지름"'),
    ('["歩く速さ(MuJoCo)"', '["보행 속도(MuJoCo)"'),
    ('"未計算"', '"계산 안 함"'),
    ('["足上げ"', '["발 들어 올림"'),
    ('"クランク <b>"', '"크랭크 <b>"'),
    ('"°</b> ターンテーブル <b>"', '"°</b> 턴테이블 <b>"'),
    ('"°</b> 前後 <b>"', '"°</b> 앞뒤 <b>"'),
    ('"°</b> 左右 <b>"', '"°</b> 좌우 <b>"'),
    ('"°</b> 接地 <b>"', '"°</b> 접지 <b>"'),
    ('state.playing ? "停止" : "歩かせる"', 'state.playing ? "정지" : "걷기"'),
    ('["設計どおり"', '["설계 그대로"'),
    ('["手持ちのフィラメント"', '["가진 필라멘트"'),
    ('["導光バーのティール"', '["도광 바 청록"'),
    ('["白い機体に赤"', '["흰 기체에 빨강"'),
    ('["黒い機体に黄"', '["검은 기체에 노랑"'),
    ('["ミントとネイビー"', '["민트와 네이비"'),
    ('["サンドとブラウン"', '["모래색과 갈색"'),
    ('"コピーしました: "', '"복사했습니다: "'),
    ('"コピーできませんでした。色コード: "', '"복사하지 못했습니다. 색 코드: "'),
    ('done("色コード: "', 'done("색 코드: "'),
]

SHELL_JS_HOOK = '$("show-sway").addEventListener("change", (event) => { state.sway = event.target.checked; });'
SHELL_JS = SHELL_JS_HOOK + '\n  $("show-shell").addEventListener("change", (event) => items.forEach((item) => { if (item.inst.part.indexOf("shell_") === 0) item.mesh.visible = event.target.checked; }));'

PANE_HOOK = '<div class="pane" id="pane-verify" role="tabpanel" aria-labelledby="tab-verify" hidden></div>'


def b64(array, dtype):
    return base64.b64encode(np.ascontiguousarray(array, dtype=dtype).tobytes()).decode("ascii")


def shell_part(path, label, up):
    mesh = trimesh.load(path)
    return dict(label=label, color="#8a96a3", printable=True, finish="matte", role=None, up=up,
                v=b64(mesh.vertices, np.float32), i=b64(mesh.faces, np.uint32), tris=int(len(mesh.faces)),
                size=[round(float(v), 1) for v in mesh.extents])


def sim_rows():
    rows = []
    for path in args.sim:
        for scenario, results in json.loads(Path(path).read_text()).items():
            for r in results:
                rows.append((scenario, r))
    return rows


def sim_section(rows):
    names = {"baseline": "Strider 원본", "shell": "+ 셸 60g", "shell_decor40": "+ 셸 + 장식 40g"}
    lines = []
    for command in (0.6, 0.8, 1.0):
        cells = []
        for scenario in ("baseline", "shell", "shell_decor40"):
            hit = [r for s, r in rows if s == scenario and r["friction"] == 0.5 and abs(r["command"] - command) < 1e-6]
            if hit:
                r = hit[0]
                cells.append(f'<td class="num">{r["speed_mm_s"]:.1f}</td>')
            else:
                cells.append('<td class="num">-</td>')
        lines.append(f'<tr><td>{int(command * 100)}%</td>{"".join(cells)}</tr>')
    falls = sum(1 for _, r in rows if r["fallen"])
    head = "".join(f"<th>{names[k]}</th>" for k in ("baseline", "shell", "shell_decor40"))
    return f'''<div class="group">
        <h2>몸통 셸</h2>
        <p class="note">고정된 요크 카라 위에 얹는 박스형 셸입니다. 본체와 바닥 링 2개 부품이고, 모서리 핀 4개로 위치를 맞춥니다. 앞면은 화면이 보이도록 트여 있습니다. 윗면과 양옆의 3.2 mm 구멍에 장식을 달 수 있습니다.</p>
        <p class="note">MuJoCo 보행 시뮬레이션 {len(rows)}건 중 넘어짐 {falls}건. 아래 표는 마찰 0.5에서 속도 명령별 전진 속도(mm/s)입니다. 100%에서는 셸을 얹으면 튀면서 거의 전진하지 못하므로 펌웨어 속도 상한을 60%로 두십시오.</p>
        <div class="tablewrap"><table><thead><tr><th>명령</th>{head}</tr></thead><tbody>{"".join(lines)}</tbody></table></div>
        <p class="note">3D 기구와 뷰어는 <a href="https://github.com/Yeq6X/stackchan-strider">Stackchan Strider</a>(Yeq6X, MIT License)를 바탕으로 했습니다. 몸통 셸 추가와 한국어화만 이 페이지에서 더했습니다.</p>
      </div>
      '''


def main():
    data = ev.collect()
    for key, label in PART_LABELS.items():
        data["parts"][key]["label"] = label

    def translate(obj):
        if isinstance(obj, dict):
            return {k: translate(v) for k, v in obj.items()}
        if isinstance(obj, list):
            return [translate(v) for v in obj]
        if isinstance(obj, str):
            return DATA_TEXT.get(obj, obj)
        return obj

    for key in ("gears", "walk", "bom"):
        data[key] = translate(data[key])
    for row in data["bom"]["parts"]:
        if row["key"] in PART_LABELS:
            row["label"] = PART_LABELS[row["key"]]
        elif row["key"].startswith("tri_lower"):
            row["label"] = PART_LABELS["tri_lower"] + row["label"][len("下三角(足)"):]

    body = shell_part(args.shell_body, "몸통 셸 본체", [0, 0, -1])
    floor = shell_part(args.shell_floor, "몸통 셸 바닥 링", [0, 0, -1])
    identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0]
    for key, part, lift in (("shell_body", body, 110.0), ("shell_floor", floor, 85.0)):
        size = part.pop("size")
        data["parts"][key] = part
        data["instances"].append(dict(name=key, part=key, group="shell", ex=[0.0, 0.0, lift], m=identity))
        data["bom"]["parts"].append(dict(key=key, label=part["label"], count=1, size_mm=size))

    template = (Path(args.strider) / "walker" / "viewer_template.html").read_text(encoding="utf-8")
    for jp, kr in TEMPLATE_TEXT:
        if jp not in template:
            raise SystemExit(f"template text not found: {jp[:60]}")
        template = template.replace(jp, kr)
    template = template.replace(SHELL_JS_HOOK, SHELL_JS, 1)
    drive_end = '<dl class="spec" id="spec"></dl>\n      </div>'
    if drive_end not in template:
        raise SystemExit("spec block not found")
    template = template.replace(drive_end, drive_end + "\n      " + sim_section(sim_rows()), 1)

    leftover = [line.strip() for line in template.splitlines()
                if re.search(r"[ぁ-んァ-ヶ]", line) and not line.strip().startswith(("//", "/*")) and "//" not in line]
    payload = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    html = template.replace("/*__DATA__*/", payload)
    license_text = (Path(args.strider) / "LICENSE").read_text(encoding="utf-8").replace("--", "- -")
    page = ('<!doctype html>\n<!--\nStackchan Strider\n' + license_text + '-->\n<html lang="ko">\n<head>\n<meta charset="utf-8">\n<title>Strider 셸 미리보기</title>\n<meta name="claude:search" content="4족 보행 로봇 베이스 위에 박스형 몸통 셸을 얹은 3D 미리보기입니다. 다리가 걷는 애니메이션을 재생하고, 회전수와 크랭크 각을 조절하고, 분해 보기와 색 바꾸기를 할 수 있습니다. 검증 탭과 부품 탭에서 간섭 검사 결과와 출력 부품 목록을 봅니다. Jansen 링키지 워커, 3D 프린트 로봇 뷰어.">\n'
            '<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">\n</head>\n<body>\n'
            + html + "\n</body>\n</html>\n")
    Path(args.out).write_text(page, encoding="utf-8")
    print(f"wrote {args.out} ({len(page) / 1e6:.2f} MB)")
    for line in leftover:
        print("JP left:", line[:120])


main()
