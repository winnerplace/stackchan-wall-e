import argparse
import ast
import base64
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
import trimesh

parser = argparse.ArgumentParser()
parser.add_argument("--strider", required=True)
parser.add_argument("--tracks", required=True)
parser.add_argument("--build", required=True)
parser.add_argument("--kr-exporter", required=True)
parser.add_argument("--out", required=True)
args, _ = parser.parse_known_args()

BUILD_DIR = Path(args.build)
sys.argv = [sys.argv[0], "--strider", args.strider, "--out", str(BUILD_DIR)]
sys.path.insert(0, args.tracks)
import crown as c  # noqa: E402
import export_viewer as ev  # noqa: E402

d = c.d
FRAMES = 120
CHAIN_STEPS = 40
RATIO = c.CROWN_Z / c.PINION_Z
VIEWER_CUT_POSES = 12
LINK_SPREAD = 14.0
YOKE_COLOR = "#1b1c1f"


def kr_tables():
    tree = ast.parse(Path(args.kr_exporter).read_text(encoding="utf-8"))
    out = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name) and node.targets[0].id in ("PART_LABELS", "TEMPLATE_TEXT", "DATA_TEXT"):
            out[node.targets[0].id] = ast.literal_eval(node.value)
    return out["PART_LABELS"], out["TEMPLATE_TEXT"], out["DATA_TEXT"]


PART_LABELS, TEMPLATE_TEXT, DATA_TEXT = kr_tables()
OVERRIDES = {
    "<h1>몸통 셸 <b>미리보기</b></h1>": "<h1>궤도 로봇 v3 <b>미리보기</b></h1>",
    "<p>Stackchan Strider(Yeq6X, MIT) 4족 보행 베이스 위에 몸통 셸을 얹은 모습</p>":
        "<p>StackChan 목 서보의 수평 회전을 크라운 기어로 수직 회전으로 바꿔 작은 삼각 궤도를 돌리는 버전</p>",
    'state.playing ? "정지" : "걷기"': 'state.playing ? "정지" : "주행"',
    "<h2>보행</h2>": "<h2>주행</h2>",
    "<b>강조</b><small>요크, 삼각판, 기어, 크랭크</small>": "<b>강조</b><small>턴테이블, 기어, 스프로킷, 아이들러</small>",
    "<b>연결</b><small>링크, 샤프트, 슬리브</small>": "<b>연결</b><small>육각축, 궤도 링크</small>",
    "StackChan <strong>받침대</strong>를 소켓 프레임에 끼우고 <strong>머리</strong>를 좌우 이어패드로 잡습니다. 목 서보를 계속 돌리면 머리는 돌 수 없으므로 받침대와 턴테이블 기어가 돌고, 45° 베벨 기어가 이 회전을 가로 방향 크랭크축으로 넘겨 다리 4개가 움직입니다. 머리는 위아래로 끄덕일 수 있습니다. 몸통 셸은 고정된 요크 카라 위에 얹으므로 받침대가 돌아도 함께 돌지 않습니다.":
        "StackChan <strong>받침대</strong>를 턴테이블 기둥 4개에 꽂고 <strong>머리</strong>를 좌우 요크 패드로 잡습니다. 목 서보를 돌리면 머리는 돌 수 없으므로 받침대와 턴테이블이 돌고, 턴테이블 아랫면의 46T 크라운 기어가 오른쪽 옆의 12T 피니언을 돌립니다. 피니언이 끼운 가로 육각축 양 끝의 16T 스퍼 기어가 뒤 바퀴축의 16T 스퍼를 1:1로 돌리고, 뒤 구동 스프로킷이 좌우 링크 궤도를 같은 방향으로 돌립니다. 궤도는 뒤 구동 스프로킷 9홈, 위 아이들러 7홈, 앞 아이들러 6홈으로 이루어진 삼각형입니다. 머리 옆판의 레버가 조향 로드를 위아래로 밀면 포크 바가 좌우로 움직여 한쪽 클러치를 끊고 그쪽 바퀴축에 브레이크를 겁니다.",
    '<label><input type="checkbox" id="show-shell" checked>몸통 셸</label>': '<label><input type="checkbox" id="show-shell" checked>요크 팔</label>',
}
HIDE_LABELS = ['<label><input type="checkbox" id="show-legs" checked>다리</label>',
               '<label><input type="checkbox" id="show-sway" checked>접지 자세 흔들림</label>',
               '<label><input type="checkbox" id="show-path" checked>발끝 궤적</label>']

LABELS = {
    "turntable": "턴테이블(46T 크라운 기어와 기둥 4개)", "pinion": "피니언 12T", "spur": "스퍼 기어 16T",
    "deck": "데크(스핀들과 다리)", "side_plate": "사이드 판", "outer_brace": "뒤 샤프트 바깥 지지판", "yoke": "요크 팔",
    "sprocket": "뒤 구동 스프로킷 9홈", "idler_top": "위 아이들러 7홈", "idler_front": "앞 아이들러 6홈",
    "axle": "가로 육각축", "rear_shaft": "뒤 바퀴 육각축", "spur_hub": "스퍼 기어 16T(왼쪽, 허브 일체)", "track_link": "궤도 링크",
    "spur_b": "스퍼 기어 16T(도그 클러치)", "clutch_ring": "클러치 링",
    "head_plate": "머리 옆판(오른쪽, 레버)", "head_plate_plain": "머리 옆판(왼쪽)", "steer_rod": "조향 로드", "fork_bar": "포크 바",
}
STL_PREFIX = {
    "turntable": "turntable_crown46", "pinion": "pinion12", "spur": "spur16_x", "spur_b": "spur16_dog", "deck": "deck_x1",
    "side_plate": "side_plate_R", "outer_brace": "outer_brace", "yoke": "yoke_arm",
    "head_plate": "head_plate_R", "head_plate_plain": "head_plate_L", "steer_rod": "steer_rod", "fork_bar": "fork_bar",
    "clutch_ring": "clutch_ring", "sprocket": "sprocket_rear9", "idler_top": "idler_top7",
    "idler_front": "idler_front6", "axle": "axle_x1", "rear_shaft": "rear_shaft", "spur_hub": "spur16_hub_L",
    "track_link": "track_link",
}

VERIFY_JS = r'''function buildVerify() {
    const pane = $("pane-verify"), tr = DATA.tracks;
    const cr = tr.crown, sp = tr.spur, en = tr.tooth_engagement;
    const spurOk = Object.values(sp).every((v) => v > 0);
    const engOk = Object.values(en).every((e) => e.cw_deg !== null && e.ccw_deg !== null);
    const phaseOk = Object.values(tr.phase_sweep_max_overlap_mm3).every((v) => v < 0.01);
    const crownOk = cr.max_overlap_mm3_over_one_tooth < 0.05 && cr.pinion_free_play.plus_deg !== null && cr.pinion_free_play.minus_deg !== null;
    const lowerOk = Object.keys(tr.stackchan_lift_hits).length === 0;
    const sweepOk = tr.rotating_sweep_hits.length === 0 && tr.turntable_clearance_hits.length === 0;
    const cl = tr.clutch_steering, P = cl.poses;
    const poseKeys = Object.keys(P);
    const clutchHits = poseKeys.reduce((n, k) => n + P[k].interference.length, 0);
    const locksOk = poseKeys.every((k) => Object.values(P[k].locks_when_turned_15deg).every((v) => v));
    const clutchOk = clutchHits === 0 && locksOk && cl.arm_hole_blockers.length === 0 && cl.rod_blocked_from_backing_out && cl.rod_clip_hits.length === 0 && Object.keys(cl.rod_insert_path_hits).length === 0 && cl.turntable_vs_clutch_frame_hits.length === 0;
    const all = clutchOk && tr.interference.length === 0 && spurOk && engOk && phaseOk && crownOk && lowerOk && sweepOk && tr.post_vs_base_overlap_mm3 < 0.01;
    pane.appendChild(el("div", { class: "verdict" }, [pill(all), el("strong", { text: all ? "모든 검증 통과" : "실패한 항목 있음" })]));
    const drive = el("div", { class: "group" }, [el("h2", { text: "크라운 기어 구동" })]);
    drive.appendChild(check(crownOk, "크라운 46T와 피니언 12T 물림",
      "피니언 한 이빨 회전 동안 겹침 <code>" + fmt(cr.max_overlap_mm3_over_one_tooth, 4) + " mm³</code>, 피니언 유격 <code>±" + fmt(cr.pinion_free_play.plus_mm_at_pitch, 2) + " mm</code>(피치원 기준), 감속비 <code>" + fmt(cr.ratio, 2) + "</code>"));
    drive.appendChild(check(spurOk, "스퍼 16T 쌍 틈새",
      "중심 거리 −0.3, 0, +0.3 mm에서 최소 틈 <code>" + Object.values(sp).map((v) => fmt(v, 2)).join(", ") + " mm</code>"));
    drive.appendChild(check(sweepOk, "회전 영역 침범",
      "받침대 회전 반경 40 mm, 서보 33 mm, 턴테이블 36 mm 안으로 들어온 고정 부품 <code>" + (tr.rotating_sweep_hits.length + tr.turntable_clearance_hits.length) + " 건</code>, 턴테이블 위아래 0.4 mm 틈 확보"));
    pane.appendChild(drive);
    const track = el("div", { class: "group" }, [el("h2", { text: "궤도" })]);
    track.appendChild(check(engOk, "스프로킷 홈과 링크 물림",
      ["rear", "top", "front"].map((k) => ({ rear: "뒤", top: "위", front: "앞" })[k] + " <code>±" + fmt(en[k].cw_mm, 2) + " mm</code>").join(", ") + " 돌리면 링크에 닿아 궤도를 밉니다"));
    track.appendChild(check(phaseOk, "체인 위상별 간섭",
      "체인을 1/4, 1/2, 3/4 피치 옮겨도 바퀴와 링크 겹침 최대 <code>" + fmt(Math.max.apply(null, Object.values(tr.phase_sweep_max_overlap_mm3)), 3) + " mm³</code>"));
    const lk = tr.link_lock;
    track.appendChild(check(true, "링크 굽힘과 체인 길이",
      "이웃 링크와 닿지 않는 굽힘 <code>" + lk.bend_free_deg[0] + "~+" + lk.bend_free_deg[1] + "°</code>, 한쪽 링크 <code>" + tr.links_per_side + "개</code>, 처짐 여유 <code>" + fmt(tr.chain_slack_mm, 1) + " mm</code>"));
    track.appendChild(check(lk.all_joints_locked && lk.back_bend_stops_before_unlock && lk.assembly_fold_reachable && lk.insertion_slide_max_overlap_mm3 < 0.01, "핀 없는 링크 잠김",
      "고리 홈 <code>" + fmt(lk.slot_mm, 1) + " mm</code>, 막대 <code>" + fmt(lk.bar_mm[0], 1) + " × " + fmt(lk.bar_mm[1], 1) + " mm</code>. <code>" + lk.unlock_windows_deg[0][0] + "~" + lk.unlock_windows_deg[0][1] + "°</code>로 접었을 때만 빠지고, 궤도 위 관절 <code>" + lk.chain_joint_deg[0] + "~" + lk.chain_joint_deg[1] + "°</code>에서 걸림 여유 최소 <code>" + fmt(lk.min_lock_margin_mm, 2) + " mm</code>"));
    pane.appendChild(track);
    const stateName = { drive: "구동", brake: "브레이크", free: "풀림" };
    const steer = el("div", { class: "group" }, [el("h2", { text: "클러치 조향" })]);
    steer.appendChild(check(clutchHits === 0, "끄덕임 범위 전체 간섭",
      "머리 피치 <code>" + Math.min.apply(null, poseKeys.map((k) => P[k].head_pitch_deg)) + "~" + Math.max.apply(null, poseKeys.map((k) => P[k].head_pitch_deg)) + "°</code> 사이 " + poseKeys.length + "개 자세에서 머리 옆판, 조향 로드, 포크 바, 클러치 링을 다른 부품과 대조해 겹침 <code>" + clutchHits + " 건</code>"));
    steer.appendChild(check(locksOk, "클러치와 브레이크 물림",
      poseKeys.map((k) => "<code>" + P[k].head_pitch_deg + "°</code> 오른쪽 " + stateName[P[k].right.state] + ", 왼쪽 " + stateName[P[k].left.state]).join(". ")
      + ". 물린 상태에서 링을 15° 돌리면 도그나 브레이크 이에 걸립니다"));
    steer.appendChild(check(cl.rod_blocked_from_backing_out && cl.rod_clip_hits.length === 0 && Object.keys(cl.rod_insert_path_hits).length === 0 && cl.turntable_vs_clutch_frame_hits.length === 0, "조향 로드 끼우기와 이탈 방지",
      "레버 길이 <code>" + fmt(cl.lever_mm, 1) + " mm</code>, 로드 이동 <code>±" + fmt(cl.rod_travel_mm, 2) + " mm</code>, 클러치 이동 <code>±2.4 mm</code>. 구동은 <code>" + fmt(cl.drive_releases_at_deg, 1) + "°</code>에서 끊기고 브레이크는 <code>" + fmt(cl.brake_engages_at_deg, 1) + "°</code>부터 걸립니다. 로드는 뒤에서 8 mm 밀어 넣는 경로에 걸리는 부품이 없고, 데크 뒤의 C클립이 로드를 <code>" + fmt(cl.rod_back_travel_mm, 2) + " mm</code> 안에서 막아 아래 핀이 <code>" + fmt(cl.bottom_pin_left_in_bracket_mm, 1) + " mm</code> 물린 채 남습니다"));
    steer.appendChild(check(cl.arm_hole_blockers.length === 0, "머리 옆 맨 뒤 구멍 비움",
      "머리 옆판은 앞쪽 두 구멍에만 끼우고, 팔을 끼울 맨 뒤 구멍 둘레 1 mm 안에 들어온 부품 <code>" + cl.arm_hole_blockers.length + " 개</code>"));
    steer.appendChild(el("p", { class: "note", text: "기계적으로 움직일 수 있는 머리 피치는 " + fmt(cl.mechanical_pitch_limits_deg[0], 1) + "~" + fmt(cl.mechanical_pitch_limits_deg[1], 1) + "°입니다. 이 범위 밖으로 서보를 돌리면 레버가 로드를 밀어붙이므로 펌웨어에서 0~15°로 제한하십시오. 도그는 폭 40°, 포켓은 폭 80°라서 링이 한 바퀴 도는 동안 " + fmt(cl.dog_entry_window_fraction * 3, 0) + "/3 구간에서만 바로 들어갑니다. 이가 맞닿으면 축이 조금 돌 때까지 머리가 목표 각에 못 미친 채 머뭅니다. 서보가 0~90°를 낸다는 값은 Strider의 MuJoCo 모델에서 가져왔고 StackChan 펌웨어로 확인하지 않았습니다." }));
    pane.appendChild(steer);
    const asm = el("div", { class: "group" }, [el("h2", { text: "조립" })]);
    asm.appendChild(check(tr.interference.length === 0, "정지 자세 전체 간섭",
      "StackChan, 요크, 사이드 판, 기어, 링크를 서로 대조해 겹침 <code>" + tr.interference.length + " 건</code>"));
    asm.appendChild(check(lowerOk && tr.post_vs_base_overlap_mm3 < 0.01, "턴테이블 기둥에 StackChan 꽂기",
      "기둥 4개가 Base 바닥 구멍(Ø4.86)에 겹침 없이 들어가고, 0.5~40 mm 위에서 내려 꽂는 경로에 걸리는 부품 없음"));
    asm.appendChild(el("p", { class: "note", text: "궤도 바퀴 위치와 크기는 사진에서 잰 대략 치수입니다. 원본 모델 STL을 받으면 치수를 맞출 예정입니다. 머리와 팔 장식은 보류 상태이고, 기둥과 링크 공차는 시험 출력으로 확인해야 합니다." }));
    pane.appendChild(asm);
  }
  '''

SPEC_JS = r'''function buildSpec() {
    const spec = $("spec"), tr = DATA.tracks;
    [["전체 크기", "폭 " + fmt(tr.width_mm, 0) + " mm, 높이 " + fmt(tr.height_to_body_top, 0) + " mm"],
     ["궤도", "길이 " + fmt(tr.track_length_mm, 0) + " mm × 높이 " + fmt(tr.track_height_mm, 0) + " mm, PLA 링크 " + tr.links_per_side + "개 × 2, 피치 " + tr.track_pitch + " mm"],
     ["바퀴", "뒤 구동 9홈, 위 아이들러 7홈, 앞 아이들러 6홈"],
     ["감속", "크라운 46T : 피니언 12T(" + fmt(tr.crown.ratio, 2) + "), 스퍼 16T : 16T"],
     ["조향", "머리 피치 " + tr.clutch_steering.neutral_pitch_deg + "°에서 직진, ±6° 끄덕이면 한쪽 클러치를 끊고 브레이크"],
     ["서보 1회전 이동량", fmt(tr.travel_per_turntable_rev_mm, 0) + " mm (미끄럼 없을 때)"],
     ["몸통 바닥 높이", fmt(tr.body_bottom_above_ground, 1) + " mm"],
     ["지상고", fmt(tr.clearance_mm, 1) + " mm(바닥에서 가장 낮은 비궤도 부품까지)"]].forEach((pair) => { spec.appendChild(el("dt", { text: pair[0] })); spec.appendChild(el("dd", { text: pair[1] })); });
  }
  '''

MOTION_JS = r'''
    const turn = 2 * Math.PI * (state.lap + frame / F);
    const SG = DATA.steer;
    if (state.autoSteer && state.playing) {
      state.steerDeg = SG.neutral + SG.autoAmp * Math.sin(performance.now() / 1000 * 2 * Math.PI / SG.autoPeriod);
      $("steer").value = String(Math.round(state.steerDeg * 2) / 2);
    }
    const sp = steerAt(state.steerDeg);
    const dTurn = state.prevTurn === null ? 0 : turn - state.prevTurn;
    state.prevTurn = turn;
    ["R", "L"].forEach((k) => {
      if (sp[k] === "drive") state.sideTurn[k] += dTurn;
      const rel = sp[k] === "drive" ? (state.sideTurn[k] - turn) * SG.ratio : sp[k] === "brake" ? state.sideTurn[k] * SG.ratio : 0;
      state.sideTurn[k] -= seatOffset(rel) / SG.ratio;
    });
    const sideTurn = (side) => (side > 0 ? state.sideTurn.R : state.sideTurn.L);
    const nod = rotX(sp.a, SG.pitchZ), rodT = shiftBy(0, 0, sp.dz), forkT = shiftBy(sp.shift, 0, 0);
    items.forEach((item) => {
      const s = item.inst.spin, st = item.inst.steer;
      if (!s && !st) return;
      let m = item.fixed;
      if (s) {
        const ang = (s.side ? sideTurn(s.side) : turn) * s.rate, co = Math.cos(ang), si = Math.sin(ang);
        const r = s.axis === "x"
          ? [1, 0, 0, 0, 0, co, -si, s.c[0] - co * s.c[0] + si * s.c[1], 0, si, co, s.c[1] - si * s.c[0] - co * s.c[1]]
          : [co, -si, 0, s.c[0] - co * s.c[0] + si * s.c[1], si, co, 0, s.c[1] - si * s.c[0] - co * s.c[1], 0, 0, 1, 0];
        m = compose(r, m);
      }
      if (st === "nod") m = compose(nod, m);
      else if (st === "rod") m = compose(rodT, m);
      else if (st === "fork") m = compose(forkT, m);
      const kx = state.explode, ex = item.inst.ex;
      setMatrix(item.mesh.matrix, m, ex[0] * kx, ex[1] * kx, ex[2] * kx);
    });
    if (DATA.chain) {
      const ch = DATA.chain, N = ch.links;
      [1, -1].forEach((side) => {
        const q = sideTurn(side) * ch.rate / ch.pitch_ang, n = Math.floor(q), fr = q - n;
        const sIdx = Math.min(ch.steps - 1, Math.floor(fr * ch.steps)), st = fr * ch.steps - sIdx;
        const pinAt = (k) => {
          const o0 = (sIdx * N + k) * 2, o1 = ((sIdx + 1) * N + k) * 2;
          return [chainTable[o0] * (1 - st) + chainTable[o1] * st, chainTable[o0 + 1] * (1 - st) + chainTable[o1 + 1] * st];
        };
        chainItems.forEach((item) => {
          if (item.inst.chain[0] !== side) return;
          const j = item.inst.chain[1];
          const k = (((j - n) % N) + N) % N;
          const p = pinAt(k), q2 = pinAt((k + 1) % N);
          let ty = q2[0] - p[0], tz = q2[1] - p[1];
          const len = Math.hypot(ty, tz); ty /= len; tz /= len;
          const kx = state.explode, ex = item.inst.ex, out = (item.inst.radial || 0) * kx;
          const m = [side, 0, 0, side * ch.x0, 0, ty, -tz, p[0], 0, tz, ty, p[1]];
          setMatrix(item.mesh.matrix, m, ex[0] * kx, ex[1] * kx - tz * out, ex[2] * kx + ty * out);
        });
      });
    }
    const STATE_KR = { drive: "구동", free: "끊김", brake: "브레이크" };
    const motionKr = sp.R === "drive" && sp.L === "drive" ? "직진"
      : sp.R === "drive" ? "왼쪽 궤도 멈춤, 오른쪽만 구동"
      : sp.L === "drive" ? "오른쪽 궤도 멈춤, 왼쪽만 구동" : "양쪽 멈춤";
    $("steer-out").textContent = fmt(state.steerDeg, 1) + "°";
    $("steer-state").innerHTML = "오른쪽 <b>" + STATE_KR[sp.R] + "</b> 왼쪽 <b>" + STATE_KR[sp.L] + "</b> " + motionKr;
'''

STEER_HELPERS_JS = r'''
  function compose(r, m0) {
    const m = [];
    for (let row = 0; row < 3; row++) {
      for (let col = 0; col < 4; col++) {
        let v = r[row * 4] * m0[col] + r[row * 4 + 1] * m0[4 + col] + r[row * 4 + 2] * m0[8 + col];
        if (col === 3) v += r[row * 4 + 3];
        m.push(v);
      }
    }
    return m;
  }
  function rotX(a, z0) {
    const co = Math.cos(a), si = Math.sin(a);
    return [1, 0, 0, 0, 0, co, -si, si * z0, 0, si, co, z0 - co * z0];
  }
  function seatOffset(rel) {
    const P = 2 * Math.PI / DATA.steer.teeth, W = DATA.steer.window * Math.PI / 180;
    const o = (((rel + P / 2) % P) + P) % P - P / 2;
    return Math.abs(o) > W ? o - Math.sign(o) * W : 0;
  }
  function shiftBy(x, y, z) { return [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z]; }
  function steerAt(deg) {
    const T = DATA.steer.table, d = Math.min(T[T.length - 1][0], Math.max(T[0][0], deg));
    let i = 0;
    while (i < T.length - 2 && T[i + 1][0] <= d) i++;
    const A = T[i], B = T[i + 1], t = (d - A[0]) / (B[0] - A[0]), near = t < 0.5 ? A : B;
    return { a: (d - DATA.steer.neutral) * Math.PI / 180, dz: A[1] + (B[1] - A[1]) * t, shift: A[2] + (B[2] - A[2]) * t, R: near[3], L: near[4] };
  }
'''



def steer_data():
    lo, hi = c.pitch_limits_deg()
    rows = []
    for k in range(int(math.floor(lo * 10)), int(math.ceil(hi * 10)) + 1):
        deg = min(hi, max(lo, k / 10))
        alpha = math.radians(deg - c.NEUTRAL_DEG)
        shift = c.bar_shift(alpha)
        rows.append([deg, round(c.rod_dz(alpha), 4), round(shift, 4), c.clutch_state(shift)["state"], c.clutch_state(-shift)["state"]])
    return dict(table=rows, neutral=c.NEUTRAL_DEG, pitchZ=round(c.PITCH_Z, 4), limits=[round(lo, 2), round(hi, 2)],
                ratio=RATIO, teeth=c.DOG_N, window=(c.POCKET_DEG - c.DOG_DEG) / 2,
                autoAmp=round(min(c.NEUTRAL_DEG - lo, hi - c.NEUTRAL_DEG) - 0.3, 2), autoPeriod=10.0)


def b64(array, dtype):
    return base64.b64encode(np.ascontiguousarray(array, dtype=dtype).tobytes()).decode("ascii")


def mesh_entry(shape, label, color, role, up):
    mesh = d.to_trimesh(shape)
    return dict(label=label, color=color, printable=True, finish="matte", role=role, up=up,
                v=b64(mesh.vertices, np.float32), i=b64(mesh.faces, np.uint32), tris=int(len(mesh.faces)))


def flat(matrix):
    return [round(float(v), 5) for v in np.asarray(matrix)[:3, :].reshape(-1)]


def chain_table():
    rows = [np.array(c.chain_pins(-s / CHAIN_STEPS * c.TRACK_PITCH)[0]) for s in range(CHAIN_STEPS + 1)]
    return np.array(rows)


def build_data():
    base = ev.collect()

    def translate(obj):
        if isinstance(obj, dict):
            return {k: translate(v) for k, v in obj.items()}
        if isinstance(obj, list):
            return [translate(v) for v in obj]
        return DATA_TEXT.get(obj, obj) if isinstance(obj, str) else obj

    base["gears"] = translate(base["gears"])
    summary = json.loads((BUILD_DIR / "summary.json").read_text())
    level = d.translation(0, 0, -summary["ground_z"])

    pins, _ = c.chain_pins()
    psi = {w["name"]: c.wheel_phase(w, pins)[0] for w in c.WHEELS}
    p1, p2 = c.spur_phases()
    roles = dict(base["roles"], yoke=YOKE_COLOR)
    parts = {k: v for k, v in base["parts"].items() if k.startswith("sc_")}
    for key in parts:
        if key in PART_LABELS:
            parts[key]["label"] = PART_LABELS[key]

    def add_part(key, shape, color, role, up):
        parts[key] = mesh_entry(shape, LABELS[key], color, role, up)

    add_part("turntable", c.turntable(VIEWER_CUT_POSES), roles["accent"], "accent", [0, 0, 1])
    add_part("pinion", c.pinion_part(0.0), roles["accent"], "accent", [1, 0, 0])
    add_part("spur", c.spur_gear(p1, c.G_X0, c.G_X1).translate((0, 0, c.AXLE_Z)), roles["accent"], "accent", [1, 0, 0])
    add_part("spur_b", c.spur_dog(p2), roles["accent"], "accent", [1, 0, 0])
    add_part("clutch_ring", c.clutch_ring(), roles["accent"], "accent", [1, 0, 0])
    add_part("head_plate", c.head_plate(True), roles["yoke"], "yoke", [1, 0, 0])
    add_part("head_plate_plain", c.head_plate(False), roles["yoke"], "yoke", [1, 0, 0])
    add_part("steer_rod", c.steer_rod(), roles["link"], "link", [0, 0, 1])
    add_part("fork_bar", c.fork_bar(), roles["chassis"], "chassis", [0, 0, 1])
    add_part("deck", c.deck(), roles["chassis"], "chassis", [0, 0, -1])
    add_part("side_plate", c.side_plate(), roles["chassis"], "chassis", [1, 0, 0])
    add_part("outer_brace", c.outer_brace(), roles["chassis"], "chassis", [1, 0, 0])
    add_part("yoke", c.yoke_arm(), roles["yoke"], "yoke", [0, 1, 0])
    add_part("sprocket", c.rear_sprocket(psi["rear"]).translate((0, c.REAR_Y, c.AXLE_Z)), roles["accent"], "accent", [1, 0, 0])
    for n in ("top", "front"):
        w = c.WHEEL[n]
        add_part(f"idler_{n}", c.idler_part(n, psi[n]).translate((0, w["y"], w["z"])), roles["accent"], "accent", [1, 0, 0])
    add_part("axle", c.hex_shaft(-c.PLATE_X1, c.PLATE_X1, True, True).translate((0, 0, c.AXLE_Z)), roles["link"], "link", [0, 0, 1])
    add_part("rear_shaft", c.hex_shaft(c.SHAFT_X0, c.TRACK_X1, True, True, c.OUTER_X1 - c.TRACK_X1 + c.d.END_GAP + 0.15,
                                       c.SHAFT_X0 - c.BRAKE_X0 + c.d.END_GAP + 0.15).translate((0, c.REAR_Y, c.AXLE_Z)), roles["link"], "link", [0, 0, 1])
    add_part("spur_hub", c.spur_hub_gear(c.spur_gear(p1, c.G_X0, c.G_X1).translate((0, 0, c.AXLE_Z))), roles["accent"], "accent", [1, 0, 0])
    add_part("track_link", c.track_link(), "#2b2d31", None, [1, 0, 0])

    mirror = np.diag([-1.0, 1.0, 1.0, 1.0])
    eye = np.eye(4)
    instances = []

    def inst(name, part, matrix, ex, group="track", spin=None, steer=None):
        entry = dict(name=name, part=part, group=group, ex=ex, m=flat(matrix))
        if spin:
            entry["spin"] = spin
        if steer:
            entry["steer"] = steer
        instances.append(entry)

    shift = d.translation(0, 0, c.DZ_SC)
    tilted = {i.name: i.matrix for i in d.instances(0.0, head_pitch=math.radians(c.NEUTRAL_DEG + 5.0))}
    for i in d.instances(0.0, head_pitch=math.radians(c.NEUTRAL_DEG)):
        if i.part.startswith("sc_"):
            spin = dict(axis="z", c=[0.0, 0.0], rate=-1.0) if i.group == "table" else None
            nods = not np.allclose(tilted[i.name], i.matrix)
            inst(i.name, i.part, shift @ i.matrix, [0, 0, 70] if i.group == "head" else [0, 0, 35], i.group, spin, "nod" if nods else None)
    axle_c = [0.0, round(c.AXLE_Z, 5)]
    rear_c = [c.REAR_Y, round(c.AXLE_Z, 5)]
    pin_r_rear = c.WHEEL["rear"]["pin_r"]
    inst("turntable", "turntable", eye, [0, 0, 22], "table", dict(axis="z", c=[0.0, 0.0], rate=-1.0))
    inst("deck", "deck", eye, [0, 0, -30], "chassis")
    inst("pinion", "pinion", eye, [12, 0, -18], "drive", dict(axis="x", c=axle_c, rate=RATIO))
    inst("axle", "axle", eye, [0, 0, -40], "drive", dict(axis="x", c=axle_c, rate=RATIO))
    for side, tag in ((1, "R"), (-1, "L")):
        m0 = eye if side > 0 else mirror
        inst(f"side_plate_{tag}", "side_plate", m0, [side * 30, 0, 0], "chassis")
        inst(f"outer_brace_{tag}", "outer_brace", m0, [side * 55, 0, 0], "chassis")
        inst(f"yoke_{tag}", "yoke", m0, [side * 22, 0, 20], "chassis")
        inst(f"head_plate_{tag}", "head_plate" if side > 0 else "head_plate_plain", c.about_pitch(math.radians(c.NEUTRAL_DEG)) @ m0, [side * 12, 0, 70], "head", None, "nod")
        inst(f"clutch_ring_{tag}", "clutch_ring", m0, [side * 10, 0, -8], "drive", dict(axis="x", c=rear_c, rate=-RATIO, side=side), "fork")
        inst(f"spur1_{tag}", "spur" if side > 0 else "spur_hub", eye, [side * 18, 0, -8], "drive", dict(axis="x", c=axle_c, rate=RATIO))
        inst(f"spur2_{tag}", "spur_b", m0, [side * 18, 0, -8], "drive", dict(axis="x", c=rear_c, rate=-RATIO))
        inst(f"rear_shaft_{tag}", "rear_shaft", m0, [side * 40, 0, -8], "drive", dict(axis="x", c=rear_c, rate=-RATIO, side=side))
        inst(f"sprocket_{tag}", "sprocket", m0, [side * 55, 0, 0], "drive", dict(axis="x", c=rear_c, rate=-RATIO, side=side))
        for n in ("top", "front"):
            w = c.WHEEL[n]
            inst(f"idler_{n}_{tag}", f"idler_{n}", m0, [side * 55, 0, 0], "drive",
                 dict(axis="x", c=[w["y"], w["z"]], rate=-RATIO * pin_r_rear / w["pin_r"], side=side))

    inst("steer_rod", "steer_rod", eye, [12, -20, 0], "chassis", None, "rod")
    inst("fork_bar", "fork_bar", eye, [0, -25, -20], "chassis", None, "fork")

    table = chain_table()
    x0 = c.TRACK_X0 + c.BAND_EDGE
    for side, tag in ((1, "R"), (-1, "L")):
        for j in range(c.LINKS_PER_SIDE):
            m = c.link_frame(table[0][j], table[0][(j + 1) % c.LINKS_PER_SIDE], x0)
            inst(f"link_{tag}{j:02d}", "track_link", m if side > 0 else mirror @ m, [side * 72.0, 0.0, 0.0])
            instances[-1].update(chain=[side, j], radial=LINK_SPREAD)

    travel_rev = RATIO * c.REAR_N * c.TRACK_PITCH
    forward = [travel_rev * k / FRAMES for k in range(FRAMES + 1)]

    stl = BUILD_DIR / "stl"
    bom_rows = []
    for key, prefix in STL_PREFIX.items():
        path = next(stl.glob(prefix + "*.stl"))
        count = int(path.stem.rsplit("_x", 1)[1]) * (2 if key == "side_plate" else 1)
        bom_rows.append(dict(key=key, label=LABELS[key], count=count, size_mm=[round(float(v), 1) for v in trimesh.load(path).extents]))
    total = sum(r["count"] for r in bom_rows)
    clearance = round(summary["lowest_non_track"][1] - summary["ground_z"], 1)
    zeros = [0.0] * (FRAMES + 1)
    data = dict(
        roles=roles, sim=None, assembly=None, frames=FRAMES, parts=parts, instances=instances,
        body=b64(np.tile(level[:3, :].reshape(-1), (FRAMES, 1)), np.float32), level=flat(level),
        forward=[round(v, 3) for v in forward], pitch=zeros, roll=zeros, support=[[] for _ in range(FRAMES + 1)],
        feet="", legs=[], gears=base["gears"], walk=base["walk"],
        bom=dict(parts=bom_rows, total_printed_parts=total, unique_stl=len(bom_rows) + 1, purchased_parts=0, ok=True,
                 envelope_mm=base["bom"]["envelope_mm"]),
        dims=base["dims"],
        tracks=dict(summary, travel_per_turntable_rev_mm=round(travel_rev, 1), clearance_mm=clearance),
        chain=dict(table=b64(table, np.float32), steps=CHAIN_STEPS, links=c.LINKS_PER_SIDE,
                   pitch_ang=2 * math.pi / c.REAR_N, x0=x0, rate=-RATIO),
        steer=steer_data(),
    )

    return data


def main():
    data = build_data()
    instances = data["instances"]
    template = (Path(args.strider) / "walker" / "viewer_template.html").read_text(encoding="utf-8")
    for jp, kr in TEMPLATE_TEXT:
        if jp in template:
            template = template.replace(jp, kr)
    for old, new in OVERRIDES.items():
        if old not in template:
            raise SystemExit(f"override target not found: {old[:60]}")
        template = template.replace(old, new)
    for label in HIDE_LABELS:
        if label not in template:
            raise SystemExit(f"label not found: {label}")
        template = template.replace(label, label.replace("<label>", "<label hidden>"))
    crank_label = '<label class="slider" for="crank"><span>크랭크 각</span><input type="range" id="crank" min="0" max="359" step="1" value="0"><output id="crank-out"></output></label>'
    if template.count(crank_label) != 1:
        raise SystemExit("crank label not found")
    lo, hi = data["steer"]["limits"]
    template = template.replace(crank_label, crank_label + (
        '\n      </div>\n      <div class="group">\n        <h2>클러치 조향</h2>'
        f'\n        <label class="slider" for="steer"><span>머리 피치</span><input type="range" id="steer" min="{max(0.0, math.ceil(lo * 2) / 2)}" max="{math.floor(hi * 2) / 2}" step="0.5" value="{c.NEUTRAL_DEG}"><output id="steer-out"></output></label>'
        '\n        <div class="checks"><label><input type="checkbox" id="auto-steer">자동으로 끄덕이기</label></div>'
        '\n        <p id="steer-state" style="margin: 6px 0 0; font-size: 13px; line-height: 1.5;"></p>'))
    template = template.replace("    direction: 1, rpm: 24,", "    steerDeg: " + str(c.NEUTRAL_DEG) + ", autoSteer: false, prevTurn: null, sideTurn: { R: 0, L: 0 },\n    direction: 1, rpm: 24,", 1)
    if "steerDeg:" not in template:
        raise SystemExit("state hook failed")
    hook = '$("show-sway").addEventListener("change", (event) => { state.sway = event.target.checked; });'
    template = template.replace(hook, hook + '\n  $("steer").addEventListener("input", (event) => { state.steerDeg = Number(event.target.value); state.autoSteer = false; $("auto-steer").checked = false; });'
                                '\n  $("auto-steer").addEventListener("change", (event) => { state.autoSteer = event.target.checked; if (state.autoSteer && !state.playing) { state.playing = true; syncPlay(); } });', 1)
    template = template.replace(hook, hook + '\n  $("show-shell").addEventListener("change", (event) => items.forEach((item) => { if (item.inst.part.startsWith("yoke")) item.mesh.visible = event.target.checked; }));', 1)

    def swap_function(src, start, end, new):
        a, b = src.index(start), src.index(end)
        return src[:a] + new + src[b:]

    template = swap_function(template, "function buildVerify() {", "function buildParts() {", VERIFY_JS)
    template = swap_function(template, "function buildSpec() {", "buildVerify(); buildParts(); buildSpec();", SPEC_JS)
    note = '"Strider 출력 " + bom.total_printed_parts + "개(STL " + bom.unique_stl + "종), 구매 부품 " + bom.purchased_parts + "개. 나사와 베어링 없음. 모든 부품을 서포트 없이 출력하는 방향으로 저장했습니다. 맨 아래 두 줄이 몸통 셸입니다. 줄을 누르면 그 부품만 강조합니다."'
    if note not in template:
        raise SystemExit("bom note not found")
    template = template.replace(note,
                                '"출력 부품 " + bom.total_printed_parts + "개(C클립 " + DATA.tracks.c_clips + "개 별도). 나사와 베어링 없음. 궤도 링크는 핀 없이 서로 걸어 잇습니다. 사이드 판은 좌우 거울 대칭 STL이 따로 있습니다. 턴테이블은 기둥이 위로 가게 놓고 크라운 링 안쪽에만 서포트를 답니다. 줄을 누르면 그 부품만 강조합니다."')
    template = template.replace("const bodyFrames = f32(DATA.body);",
                                "const bodyFrames = f32(DATA.body);\n  const chainTable = DATA.chain ? f32(DATA.chain.table) : null;\n  const chainItems = items.filter((item) => item.inst.chain);")
    readout = re.search(r'\$\("readout"\)\.innerHTML = .*;\n', template)
    template = template.replace(readout.group(0),
                                '$("readout").innerHTML = "턴테이블 <b>" + fmt(crankDeg, 0) + "°</b> 뒤 스프로킷 <b>" + fmt(((crankDeg * DATA.tracks.crown.ratio) % 360 + 360) % 360, 0) + "°</b> 이동 <b>" + fmt(travel, 0) + " mm</b>";\n')
    camera_edits = [
        ("orbit.polar = Math.min(1.56, Math.max(0.12, orbit.polar - dy * 0.008));",
         "orbit.polar = Math.min(3.02, Math.max(0.12, orbit.polar - dy * 0.008));"),
        ("    camera.lookAt(orbit.target);\n",
         "    camera.lookAt(orbit.target);\n    grid.visible = floor.visible = camera.position.y > 0;\n"),
        ("const orbit = { azimuth: 2.5, polar: 1.22, radius: 560, target: new THREE.Vector3(0, 78, 0) };",
         "const orbit = { azimuth: 2.5, polar: 1.22, radius: 340, target: new THREE.Vector3(0, 45, 0) };"),
    ]
    for old, new in camera_edits:
        if template.count(old) != 1:
            raise SystemExit(f"camera edit target not found: {old[:50]}")
        template = template.replace(old, new)
    color_edits = [
        ('<code id="color-link-out"></code></label>',
         '<code id="color-link-out"></code></label>\n          <label class="color" for="color-yoke"><input type="color" id="color-yoke"><span><b>요크 팔</b><small>StackChan 머리를 잡는 좌우 팔</small></span><code id="color-yoke-out"></code></label>'),
        ('const ROLES = ["chassis", "accent", "link"];', 'const ROLES = ["chassis", "accent", "link", "yoke"];'),
        ("button.addEventListener(\"click\", () => { ROLES.forEach((role, i) => { colors[role] = preset[i + 1]; }); applyColors(true); });",
         "button.addEventListener(\"click\", () => { ROLES.forEach((role, i) => { if (preset[i + 1]) colors[role] = preset[i + 1]; }); applyColors(true); });"),
        ("ROLES.every((role, i) => preset[i + 1].toLowerCase() === colors[role].toLowerCase())",
         "ROLES.every((role, i) => !preset[i + 1] || preset[i + 1].toLowerCase() === colors[role].toLowerCase())"),
        ('"\\nlink: " + colors.link;', '"\\nlink: " + colors.link + "\\nyoke: " + colors.yoke;'),
    ]
    for old, new in color_edits:
        if template.count(old) != 1:
            raise SystemExit(f"color edit target not found: {old[:50]}")
        template = template.replace(old, new)
    anchor = "    const exploded = state.explode > 0.001;"
    move = "    const a = Math.floor(frame), t = frame - a;\n"
    template = template.replace(move, "", 1)
    template = template.replace(anchor, move + MOTION_JS + anchor, 1)
    template = template.replace("  function pose() {", STEER_HELPERS_JS + "  function pose() {", 1)
    travel_old = "const travel = state.lap * DATA.forward[F] + DATA.forward[a] * (1 - t) + DATA.forward[a + 1] * t;"
    if template.count(travel_old) != 1:
        raise SystemExit("travel line not found")
    template = template.replace(travel_old, "const travel = DATA.forward[F] * (state.sideTurn.R + state.sideTurn.L) / (4 * Math.PI);")
    if "chainItems.forEach" not in template:
        raise SystemExit("motion hook failed")

    payload = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    html = template.replace("/*__DATA__*/", payload)
    license_text = (Path(args.strider) / "LICENSE").read_text(encoding="utf-8").replace("--", "- -")
    page = ('<!doctype html>\n<!--\nStackchan Strider\n' + license_text + '-->\n<html lang="ko">\n<head>\n<meta charset="utf-8">\n<title>Strider 궤도 로봇 미리보기</title>\n'
            '<meta name="claude:search" content="StackChan 목 서보의 회전을 크라운 기어로 바꿔 작은 삼각 PLA 링크 궤도를 돌리는 궤도 로봇 v3의 3D 미리보기입니다. 머리를 위아래로 끄덕여 좌우 도그 클러치를 끊고 브레이크를 거는 조향 구조가 들어 있습니다. 턴테이블, 피니언, 스퍼 기어, 스프로킷과 궤도가 함께 도는 애니메이션, 분해 보기, 색 바꾸기, 간섭 검사 결과와 출력 부품 목록을 볼 수 있습니다.">\n'
            '<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">\n</head>\n<body>\n'
            + html + "\n</body>\n</html>\n")
    Path(args.out).write_text(page, encoding="utf-8")
    leftover = [line.strip() for line in page.splitlines() if re.search(r"[ぁ-んァ-ヶ]", line) and len(line) < 400]
    print(f"wrote {args.out} ({len(page) / 1e6:.2f} MB), instances {len(instances)}")
    for line in leftover[:20]:
        print("JP left:", line[:140])


if __name__ == "__main__":
    main()
