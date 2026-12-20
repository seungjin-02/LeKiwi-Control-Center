async (page) => {
  const errors = [];
  page.on("pageerror", (e) => errors.push(String(e)));
  await page.setViewportSize({ width: 390, height: 844 });
  const wait = async (f) => page.waitForFunction(f, null, { timeout: 16000 });
  const click = async (s) => {
    await page.locator(s).click({ timeout: 3000 });
    await page.waitForTimeout(180);
  };
  const check = (ok, label) => {
    if (!ok) throw Error(label);
  };
  const hold = async (s, x, y, ms = 350) => {
    const el = page.locator(s);
    await el.scrollIntoViewIfNeeded();
    const b = await el.boundingBox();
    await page.mouse.move(b.x + b.width * x, b.y + b.height * y);
    await page.mouse.down();
    await page.waitForTimeout(ms);
    const value = await page.locator("#values").innerText();
    await page.mouse.up();
    await page.waitForTimeout(200);
    return value;
  };
  const joints = async () =>
    (await page.locator("#values").innerText())
      .split("\n")
      .map((s) => parseFloat(s.match(/-?\d+(?:\.\d+)?°/)[0]));
  await wait(
    () => document.querySelector("#link").textContent === "테스트 연결",
  );
  await click("#enable");
  check(
    !(await hold(".stick >> nth=0", 0.5, 0.12)).includes("전진 0%"),
    "drive",
  );
  check(
    (await page.locator("#values").innerText()).includes("전진 0%"),
    "drive stop",
  );
  await click("[data-tab=joint]");
  await click("#enable");
  const direct = await page.locator(".row output").first().innerText();
  await hold(".row:first-child button:last-child", 0.5, 0.5);
  check(
    direct !== (await page.locator(".row output").first().innerText()),
    "existing direct",
  );
  await click("#initialReturn");
  await wait(() => state.atInitial && !state.returning);
  await click("[data-tab=eef]");
  await click("#enable");
  await wait(() =>
    document.querySelector("#values").textContent.includes("어깨 회전"),
  );
  const directions = [
      [0, 0.85, 0.5, 0, -1],
      [0, 0.15, 0.5, 0, 1],
      [0, 0.5, 0.15, 1, -1],
      [0, 0.5, 0.85, 1, 1],
      [1, 0.85, 0.5, 2, 1],
      [1, 0.15, 0.5, 2, -1],
      [1, 0.5, 0.15, 3, 1],
      [1, 0.5, 0.85, 3, -1],
    ],
    results = [];
  for (const [stick, x, y, axis, sign] of directions) {
    const before = await joints();
    await hold(".stick >> nth=" + stick, x, y);
    const after = await joints();
    const delta = after.map((v, i) => v - before[i]);
    check(
      delta[axis] * sign > 0,
      "axis direction " +
        directions.indexOf(
          directions.find((d) => d[0] === stick && d[1] === x && d[2] === y),
        ),
    );
    check(
      delta.every((v, i) => i === axis || Math.abs(v) < 0.1),
      "other axis changed " + delta,
    );
    results.push(delta);
  }
  const diagonals = [
      [0, 0.85, 0.65, 0],
      [0, 0.65, 0.85, 1],
      [1, 0.85, 0.65, 2],
      [1, 0.65, 0.85, 3],
    ],
    diagonalResults = [];
  for (const [stick, x, y, axis] of diagonals) {
    const before = await joints();
    await hold(".stick >> nth=" + stick, x, y);
    const after = await joints();
    const delta = after.map((v, i) => v - before[i]);
    check(Math.abs(delta[axis]) > 0, "diagonal selected");
    check(
      delta.every((v, i) => i === axis || Math.abs(v) < 0.1),
      "diagonal other axis " + delta,
    );
    diagonalResults.push(delta);
  }
  const left = page.locator(".stick").first();
  await left.scrollIntoViewIfNeeded();
  const b = await left.boundingBox();
  const pos = (x, y) => page.mouse.move(b.x + b.width * x, b.y + b.height * y);
  await pos(0.85, 0.5);
  await page.mouse.down();
  await page.waitForTimeout(240);
  const locked = await joints();
  await pos(0.6, 0.85);
  await page.waitForTimeout(250);
  const stillLocked = await joints();
  check(
    stillLocked[0] < locked[0] && Math.abs(stillLocked[1] - locked[1]) < 0.1,
    "axis stays locked",
  );
  await pos(0.5, 0.5);
  await page.waitForTimeout(230);
  const neutral = await joints();
  await page.waitForTimeout(120);
  check(
    JSON.stringify(neutral) === JSON.stringify(await joints()),
    "neutral stops",
  );
  await pos(0.5, 0.15);
  await page.waitForTimeout(250);
  await page.mouse.up();
  await page.waitForTimeout(200);
  const switched = await joints();
  check(
    switched[1] < neutral[1] && Math.abs(switched[0] - neutral[0]) < 0.1,
    "neutral reselects",
  );
  const cdp = await page.context().newCDPSession(page);
  const r = await page.locator(".stick").last().boundingBox();
  const beforeTouch = await joints();
  await cdp.send("Input.dispatchTouchEvent", {
    type: "touchStart",
    touchPoints: [
      { id: 1, x: b.x + b.width * 0.82, y: b.y + b.height * 0.5 },
      { id: 2, x: r.x + r.width * 0.5, y: r.y + r.height * 0.18 },
    ],
  });
  await page.waitForTimeout(350);
  await cdp.send("Input.dispatchTouchEvent", {
    type: "touchEnd",
    touchPoints: [],
  });
  await page.waitForTimeout(250);
  const afterTouch = await joints();
  const touchDelta = afterTouch.map((v, i) => v - beforeTouch[i]);
  check(
    touchDelta[0] < 0 &&
      touchDelta[3] > 0 &&
      Math.abs(touchDelta[1]) < 0.1 &&
      Math.abs(touchDelta[2]) < 0.1,
    "two touch pads " + touchDelta,
  );
  await cdp.detach();
  const beforeRoll = await page.locator("#wristValue").innerText();
  await hold("#wristTarget", 0.85, 0.5);
  check(
    beforeRoll !== (await page.locator("#wristValue").innerText()),
    "wrist slider",
  );
  const beforeGrip = await joints();
  await hold("#grip button:last-child", 0.5, 0.5);
  check(
    JSON.stringify(beforeGrip) === JSON.stringify(await joints()),
    "gripper moved other joints",
  );
  const gripBeforeReturn = await page.evaluate(() => state.q[5]);
  await click("#initialReturn");
  await wait(() => state.atInitial && !state.returning);
  check(
    (await page.evaluate(() => state.q[5])) === gripBeforeReturn,
    "return preserves gripper",
  );
  await click("#stop");
  await click("#relax");
  await click("#relax");
  await click("[data-tab=manage]");
  await wait(() =>
    document.querySelector("#count").textContent.includes("9 / 9"),
  );
  check(
    await page.evaluate(() => document.documentElement.scrollWidth <= 390),
    "width",
  );
  check(!errors.length, errors.join("\n"));
  return {
    directions: results,
    diagonals: diagonalResults,
    twoTouch: touchDelta,
    roll: beforeRoll + " -> " + (await page.locator("#wristValue").innerText()),
    width: 390,
    errors: errors.length,
  };
};
