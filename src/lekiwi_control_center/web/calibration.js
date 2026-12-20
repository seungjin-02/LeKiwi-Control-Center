const jointKeys = [
  "shoulder_pan",
  "shoulder_lift",
  "elbow_flex",
  "wrist_flex",
  "wrist_roll",
  "gripper",
];

function initCalibration() {
  names.forEach((name) => {
    const row = document.createElement("div");
    row.className = "measure";
    row.innerHTML =
      "<div><b></b><span></span><output></output></div>" +
      '<div class="track"><div></div><i></i><em></em></div>';
    row.querySelector("b").textContent = name;
    $("ranges").append(row);
  });
}

function renderCalibration(s) {
  const measuring = s.stage === "range";
  const centering = s.stage === "center";
  const awaitingRanges = s.stage === "range_ready";
  const active = measuring || centering || awaitingRanges;
  const done = s.measured.filter((v, i) => v && i !== 4).length;
  $("calTitle").textContent = centering
    ? "1 · 중앙 자세 설정"
    : awaitingRanges
      ? "2 · 범위 측정 준비"
      : measuring
        ? "3 · 관절 범위 측정  " + done + "/5"
        : s.ready
          ? "캘리브레이션 완료"
          : "팔로워 캘리브레이션";
  $("guide").textContent = centering
    ? "팔을 받친 채 각 관절을 손으로 가동 범위 중앙에 놓고 확정하세요."
    : awaitingRanges
      ? "초기 자세 기록 완료. 팔을 받친 상태에서 범위 측정을 시작하세요."
      : measuring
        ? "각 관절을 손으로 양쪽 끝까지 천천히 움직이세요. 값은 모터 틱입니다."
        : s.ready
          ? "팔 조작 탭을 사용할 수 있습니다."
          : "팔을 받치고 토크를 해제한 뒤 시작하세요.";
  $("step").textContent = centering
    ? "중앙 자세 확정"
    : awaitingRanges
      ? "범위 측정 시작"
      : measuring
        ? "측정 완료 및 저장"
        : s.ready
          ? "다시 보정"
          : "캘리브레이션 시작";
  $("step").dataset.op = centering
    ? "middle"
    : awaitingRanges
      ? "ranges_start"
      : measuring
        ? "finish"
        : "start";
  $("step").disabled =
    s.torque || s.mode !== "idle" || s.fault || (measuring && done !== 5);
  $("cancel").hidden = !active;
  $("ranges").hidden = !measuring;
  $("legend").hidden = !measuring;
  if (!measuring) return;

  [...$("ranges").children].forEach((row, i) => {
    const record = s.ranges["arm_" + jointKeys[i]];
    const full = i === 4;
    const low = full ? 0 : record.min;
    const high = full ? 4095 : record.max;
    const percent = (value) => (100 * value) / 4095 + "%";
    row.classList.toggle("complete", s.measured[i]);
    row.querySelector("span").textContent = full
      ? "전 범위 고정"
      : s.measured[i]
        ? "✓"
        : "측정 중";
    row.querySelector("output").textContent = [
      low,
      record.center,
      record.now,
      high,
    ]
      .map(Math.round)
      .join(" / ");
    const track = row.querySelector(".track");
    track.firstElementChild.style.left = percent(low);
    track.firstElementChild.style.width = percent(high - low);
    track.querySelector("i").style.left = percent(record.center);
    track.querySelector("em").style.left = percent(record.now);
  });
}
