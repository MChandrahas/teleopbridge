# TeleopBridge

Drive a robot arm from a web page and pack groceries into a tote. Live video comes back over WebRTC, and if the link drops, the arm stops itself.

[Watch the 26-second demo](docs/demo.mp4). In it, a script presses the keys, not a person.

**The arm is simulated** (a Franka arm in MuJoCo). There is no physical robot in this project. The webcam and the video link are real.

## Run it

Needs Git and Python 3.12. In PowerShell:

```powershell
git clone https://github.com/MChandrahas/teleopbridge
cd teleopbridge
py -3.12 -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
.venv\Scripts\python -m server.app
```

Then open http://127.0.0.1:8000. On Linux, use `.venv/bin/python`. Linux has not been tested yet.

## Controls

| Action | Keyboard | Gamepad |
| --- | --- | --- |
| Allow motion (deadman) | hold Space | hold LB |
| Forward, back, left, right | W, S, A, D | left stick |
| Up, down | R, F | right stick, up and down |
| Turn the wrist | Q, E | right stick, left and right |
| Close, open the gripper | C, O | RT, LT |
| Go slowly | Shift | push the stick less |
| E-stop | Esc | B |

The webcam is off until you press **Turn on webcam**. It goes off when you press the button again, close the page, or another page takes control. The picture goes only to your page and is not recorded.

To pick up a tall item, grip it near the top. The fingers are only 37 mm deep.

## Safety rules

- The arm moves only while the deadman is held.
- If no valid command arrives for 120 ms, the arm stops and holds its position.
- After a lost link, a reconnect or an e-stop, the operator must let go of the deadman and press it again.
- The e-stop stays on until someone resets it, even if the page reconnects.
- The server checks every message and caps speed at 0.25 m/s, whatever the page sends.
- Commands that arrive late (over 100 ms) or out of order are dropped.
- When something blocks the arm, it stops pushing harder instead of forcing its way.
- Other websites open in the same browser cannot reach the arm or the webcam.

## Measured results

Laptop with an Intel Core Ultra 9 386H and integrated graphics, Windows 11, everything on one machine, both robot cameras streaming. Measured 2026-12-25. These are not numbers for a real network yet.

| Check | Target | Result |
| --- | --- | --- |
| Last command to arm still, 20 killed links and 5 silent ones | 200 ms or less | median 135 ms, worst 167 ms |
| Control cycle | 20 ms, within 5 ms | 99% under 20.6 ms, one cycle of 26.2 ms in 2,220 |
| Command delay, sent to confirmed used by the arm | 95% under 50 ms | 95% under 18 ms |
| Video delay, scene drawn to shown on the page | 95% under 150 ms | overhead 95% under 83 ms, wrist 95% under 85 ms |
| Frame rate, robot cameras | 30 | 27 to 31 on the page |
| Frame rate, webcam | 30 | 15 in a dark room. Not yet measured in good light |

The delay figures are the worst 10-second stretch of two demo runs. Each video frame carries the time it was taken as a strip of black and white blocks under the picture. The page reads that strip from the frame on screen, corrects for the difference between the two clocks, and crops it off. For the webcam, the time before the frame reaches this program is not included.

## Tests

```powershell
.venv\Scripts\python -m pytest
node --test tests/input.test.js tests/measure.test.js
.venv\Scripts\python -m tests.link_drop
```

The last one starts the real server, watches both cameras and cuts the operator link 25 times. It takes about 40 seconds.

`.venv\Scripts\python -m tools.demo` records the demo again and prints the delay figures. It needs Edge or Chrome.

## Status

Milestones 1 and 2 of 5 are done: the arm, controls and safety stops, then live video, webcam and delay figures. Known limits:

- Gamepad support has only been tested with a simulated gamepad, not a real one.
- The simulator runs inside the server program. The tests kill the operator's side of the link, not the server.
- If WebRTC cannot connect, the robot views fall back to plain JPEG pictures, and the webcam is not available.
- Everything has run on one machine. A second device and bad networks come in milestones 3 and 4.
- Recording and replay are milestone 3. The "Report issue" button comes with milestone 4, when there is something for it to save.
- Reconnecting takes a button press. Automatic reconnect is milestone 4.
- No logins or encryption. It listens on this computer only, unless you pass `--host 0.0.0.0`.

## License and credits

This project is under the [MIT license](LICENSE). The arm model is from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) (Apache 2.0, see `third_party/franka_emika_panda/LICENSE`). At load time this project makes the gripper squeeze harder, because the stock one drops the groceries.
