# Rig session checklist

Run through this **before every hardware session** (FP-60). One person runs the rig; nobody else reaches into the arm's path. Tick each line; stop and fix anything that does not match.

There is **no hardware emergency stop** (team decision, FP-60): the **12 V switch** is the manual stop. Keep a hand near it whenever 12 V is on.

## 1. Before power (12 V OFF)

- [ ] 12 V switch **off**, within reach of the hand you keep free. Supply connected, 12 V.
- [ ] Area clear: nothing within the arm's circle, no loose cables, tools or fingers in its path.
- [ ] Mechanics: arm and pendulum screws tight, pendulum swings freely, the arm turns by hand with the usual small play.
- [ ] Wiring: motor leads, encoder, MT6701 and driver connectors seated (see `hardware/wiring.md`).
- [ ] Pendulum cable not wound up: the arm has been turned back to the middle.
- [ ] **Pendulum hanging still, arm in the middle of its travel.** Both zeros are taken when the board starts.
- [ ] USB connected; COM3 shows in Device Manager.

## 2. Software (12 V still OFF)

- [ ] MATLAB with the project open; on the branch you mean to test (`git status`).
- [ ] **Only after a change in `params/` or the model:** close the console, then `rigBuild`. Check its printout: the rig gains and the capture region you expect (it builds with `params/rigGains.m`).
- [ ] `rigConsole` → **CONNECT**. Check:
  - frames counting, **lost 0, bad 0**
  - **Mode: Idle, Trip: 0**
  - MOTOR, ENABLE, SWING-UP all **Off**
- [ ] Sensors by hand: lift the pendulum to upright, and the pendulum plot goes to about 0°; let it hang again. Turn the arm a little counterclockwise (seen from above), and the arm plot goes positive; put it back in the middle.
- [ ] Pick the **law** and **MAX VOLTAGE**: 4 V for the first balance of the day, up to 11 V for swing-ups.

## 3. Power on

- [ ] **12 V on.** Hand near the switch from now on.
- [ ] MOTOR **on**, ENABLE still off: **nothing may move.** If anything moves, 12 V off at once.
- [ ] Balance test: hold the pendulum upright and still, ENABLE on, let go at once.
- [ ] Swing-up test: pendulum hanging still, SWING-UP on, then ENABLE on.
- [ ] **RECORD** every test you will want later; give it a test name and a note before stopping.

## 4. During the session

- **STOP** (console) switches MOTOR, ENABLE and SWING-UP off at once. **12 V off** if anything looks wrong; think afterwards.
- The board protects itself; know what each reaction means:

| You see | Meaning | What to do |
|---|---|---|
| Trip 1 | arm past 120° | it re-arms by itself once the arm is back and still for 1 s; push it back by hand if it stopped past 110° |
| Trip 2 | arm faster than 10 rad/s for 0.15 s | as trip 1 |
| Trip 3 | the pendulum sensor missed 3 reads in a row (15 ms), or more than 5 in 1 s; fewer are ridden through with the last angle, and the console counts them | MOTOR off and on to clear it; check the MT6701 wiring if it repeats |
| Trip 4 | voltage pinned at MAX VOLTAGE for 0.5 s | as trip 1; often a pendulum held by hand |
| Mode SafeStop | arm past 150° | latched: ENABLE off, bring the arm back by hand, ENABLE on |
| Mode Recover | the arm was heading past 100° | nothing: it brakes, comes back to the middle, swings up again |
| "The link was lost…" | no command reached the board for 0.5 s; it switched MOTOR, ENABLE and SWING-UP off. The bridge covers a MATLAB stall of up to 1 s, so this means the cable or the bridge, or MATLAB held up for over 1 s | check the USB cable; look at the stalls line under the twin; set VIEW to Off; switch them on again in the console |
| Stalls line orange | MATLAB was held up for over 0.7 s, close to the bridge's 1 s | set VIEW to Off (the 3D view is the heaviest drawing) |
| NO DATA | the console hears nothing | board not built or loaded, wrong port, cable out. The board stays off by itself |

- **Never force-close MATLAB while the console is connected.** Windows can leave the port stuck until the USB cable is unplugged. Use DISCONNECT or close the window.

## 5. After the session

- [ ] **STOP**, then **12 V off**.
- [ ] Stop any recording and check its file is in `data/` (the console shows its name).
- [ ] **DISCONNECT**, close the console.
- [ ] Pendulum hanging, arm in the middle, cable not wound.
- [ ] Commit the runs you keep with the ticket they belong to, with a line on what each one shows.
