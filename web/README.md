# The cell's window in a browser

The interactive window of the pick-and-place cell (`pick_place/cell_app.py`) as a web page, next
to Kit's viewport streamed over WebRTC. The viewport in the page is the real one: click it, then
orbit and zoom as in Isaac Sim.

```
browser (this folder)                       Isaac Sim: cell_app.py --web
┌─────────────────────┬─────────┐
│ <video>: viewport   │ panel   │ ◄── WebRTC ──►  omni.kit.livestream.app (49100/TCP, 47998/UDP)
│ mouse/keys → Kit    │         │ ◄── JSON ────►  omni.kit.livestream.messaging
└─────────────────────┴─────────┘                    livestream.py, web_bridge.py, cell_control.py,
                                                     viewport_cameras.py
```

## Requirements

- **Isaac Sim 6.2**, as for the rest of the project.
- **The GPU for the stream's encoder.** On a PC with integrated graphics too, Windows may list the
  integrated GPU first, and Kit's encoder (NVENC) takes that one: the stream connects, then drops at
  once, with `NV_ENC_ERR_NO_ENCODE_DEVICE` in Kit's log. In Windows Settings > System > Display >
  Graphics, add `C:\issacsim-6-2\kit\python\kit.exe` (what `python.bat` runs) and set it to **High
  performance**.
- **Node.js** 20 or later, and a Chromium browser (Chrome, Edge).
- **The client library**, `@nvidia/ov-web-rtc` 6.x, is on NVIDIA's npm registry, not on npmjs.com;
  `.npmrc` here points `@nvidia` packages at it.

## Run it

```powershell
cd web
npm install                       # once
C:\issacsim-6-2\python.bat ..\pick_place\cell_app.py --web    # in another terminal, from the repo
npm run dev                       # then open http://localhost:5173
```

`cell_app.py --web` takes the window's options (`--perception camera`, `--grippers`, ...). The page
can be opened first: it waits for Kit's stream, which starts while the cell is being built, and the
panel fills in once Kit's log says `the web page can connect over the stream`. For Kit on another machine, open
`http://localhost:5173/?server=<kit-host>` (and `&port=` for another signalling port); the streaming
ports, 49100/TCP and 47998/UDP, must be open there.

One page at a time: Kit streams to one client. A reload can take up to half a minute to reconnect,
while Kit closes the previous stream.

To tell the cell what to do in a sentence, start the instruction service first (it asks Claude: the
key from `ANTHROPIC_API_KEY`, in the environment or in `.env` at the repository's root), then give
Kit its address:

```powershell
.venv\Scripts\python.exe pick_place\instruction_server.py --port 8770     # from the repo
C:\issacsim-6-2\python.bat pick_place\cell_app.py --web --instructions http://127.0.0.1:8770
```

## Use it

- **The viewport:** click it to give it the mouse wheel and the keyboard, then use Isaac Sim's
  controls: Alt + left drag orbits, the wheel zooms. Clicking the panel takes them back; what is
  typed into the panel never reaches Kit.
- **The camera:** the menu on the viewport's top left chooses the camera Kit's viewport looks
  through, as Isaac Sim's camera menu does: Perspective, Top, Front, Right, and with
  `--perception camera` or `ros` the wrist camera. It works at any time, even while cycles run: it
  changes what the stream shows, not the cycle, nor the wrist camera's images. After another
  gripper is chosen, the viewport keeps its camera; the wrist camera is on every gripper's cell.
  Top, Front and Right look at the whole stage from far off, as in Isaac Sim; the wheel zooms them,
  slowly.
- **The grid:** under the camera menu, *Grid* has Kit draw its grid on the table's plane, as Isaac
  Sim's Show By Type > Grid. It starts off: the stream shows the grid only in the frames Kit draws
  while the simulation waits for a plan, so it came and went. It can be turned at any time.
- **The unit:** under the camera menu, the stage's unit of length (`unit m`), from Kit; hovering
  over it says it in full. It stands in for Kit's unit box at the viewport's bottom left (the `m`),
  which the stream leaves out. The stream shows neither Kit's grid nor its axes: without its UI Kit
  hides the axes, and the grid, though in Kit's own pictures of the viewport, is not in the stream.
- **The panel:** as Kit's (see `pick_place/README.md`, *The interactive window*): gripper, object,
  start pose (sent on Enter or when the field is left), the place (a spot, or a point by x and y in
  metres, sent on Enter or when both fields are left), *Run 1 cycle*, *Run 5 cycles*, *Stop after
  this cycle*, the cycle's latest step, and the results so far. While cycles run or the cell is
  being built, the controls are off; an action Kit refuses says why under the status.
- **Picking the place in the view:** *Pick in the view*, then click the table in the viewport. Kit
  follows the line of sight through that point, from the camera the viewport looks through (any of
  them), to the table's top, and the place becomes that point, to the millimetre; its x and y show in
  the fields, to be refined there. The click is the page's, not Kit's: the view neither orbits nor
  selects, while the camera menu still works. *Cancel*, or Esc, gives up. A click off the table, or
  where the view does not look down on it (Front and Right look along it), is refused with why. It is
  as fine as a pixel of the view is on the table: a few millimetres in Top as it opens.
- **Telling the cell what to do** (with `--instructions`): the panel then has two tabs, *Manual*
  (the controls above) and *Conversation*. One is at work at a time, and a dot marks it: while
  cycles run or the cell is being built from *Manual*, nothing can be said or confirmed; while
  Claude reads what was said, or a confirmed move's cycle runs, the manual controls are off (Kit's
  own panel's too). Kit refuses the other's actions meanwhile, with why; the camera menu works at
  any time.

  *Conversation* is in two parts. Above, a card shows the scene as Claude gets it with the next
  sentence: what is chosen now, the objects offered (by kind; the full name on hover), the spots,
  where on the table a free point may be, and what x and y mean. Below, a chat: type a sentence, in
  any language ("把杯子放到藍色標記上", "the mug 10 cm left of the red marker"), and Enter. It goes
  to the right, Claude's reply to the left; while Claude reads, the chat says so. Under each reply,
  *details* unfolds how it was read: the model, how long it took, and each request to Claude with
  its tokens and the action as Claude wrote it, with why the service sent a move back. A move it reads
  comes as a card in the chat, to *Confirm* (the object and the place chosen, then one cycle with
  the planner) or *Dismiss*; nothing is done before. Several moves asked for in order ("the mug on
  t1, then the block on t2") come as a plan, numbered on the card, and run one cycle a move once
  confirmed; *Stop after this move* in the chat ends it early. A move takes the object from its
  start spot or from where the move before left it, as Claude reads the sentence: "put the block on
  t1, then move it from t1 to t2" is two moves, the second from t1 ("from where it lies" on the
  card), and "now move it 10 cm left" goes on from there. Confirmed moves leave the object where it
  lies, which the scene card's *Object* row names, with whether a move can go on from there. It
  cannot after a move that left the object over or off the table, for another object, with
  `--perception ros` or `blind` (the object_locator node, or blind the robot, takes the object to be
  at its start spot), or after a cycle
  from the *Manual* tab, which starts at a start pose again. A plan stops before a move that
  cannot go on, and says why. In the results list such a cycle reads `lies` for its start pose.
  With `--perception camera` the wrist camera looks where the robot put the object down (the last
  move's target), not at its start spot, and the cycle goes on from the pose it finds there.
  Accepted on 2026-12-03 with the camera (2F-140, toy block): blue, 4.3 mm, found there 0.4 mm
  off; from blue to red, misplaced 21.9 mm (grasp 85 shoves the block about 20 mm as it closes,
  which only the true pose's slip correction makes up for); "再往左移 10 公分" from there: the camera,
  looking at red, found the block 22 mm off it, 0.6 mm from its true pose, and put it down 8.3 mm
  from the target.
  Accepted on 2026-12-03 (2F-140, toy block): blue, then from blue to red, 0.3 and 1.3 mm; "再往左移
  10 公分", from red, 0.3 mm; "the cup from where it is" made Claude ask which cup and say it
  would come from its start spot. A confirmed move's outcome comes into the chat
  too ("placed, 0.3 mm from the target"); its cycle goes into the results list as any other, which
  leaves out the conversation. With `--policy` (a policy drives the arm, not the planner) a card in the chat
  shows the policy at work as it goes, up to four times a second and at each turn of the gripper:
  what drives the arm, what it was told, the requests so far with the last one's time and the mean,
  how many actions it gave, the gripper, the tool's position, and the seconds gone of the most. Once
  the cycle ends, *details* under its outcome keeps what the policy did: its requests (time,
  milliseconds, actions), the gripper's turns, how it ended, and why it stopped if it did. When a sentence leaves something open, Claude asks back, and the
  next sentence answers it: the conversation goes on until Kit stops. A move the cell cannot take (an
  object not offered, a point too near the edge or the arm's base) is not proposed, and the reply
  says why.
- **Commands** (in the chat): type `/`, and a list of the chat's commands opens over the box, as
  `@` opens a file list in a coding agent. Typing filters it; the arrow keys choose, Enter runs the
  chosen one, Tab writes it out, Escape closes the list. Commands go to the page, never to Claude.
- **Targets of your own**: the command `/add-target-position`. A card opens, and the
  viewport takes clicks: each click on the table adds a target to the card, named t1, t2, ... and
  coloured from a palette, both to change there (or take it off with ×). A click off the table, too
  near its edge, the arm's base or the pick spot says why on the card. *Confirm* on the card, or
  確認 typed in the chat, has Kit add them: each gets a disc in its colour on the table, and from
  then on it is a spot like the three, in the place list, in the scene card and to name in a
  sentence, for every cycle until Kit stops. *Cancel*, or 取消, drops the card.
- **The results** are a bar at the panel's bottom edge: how many cycles and the latest result. Click
  it to open the list upward; drag its top edge (or the arrow keys on it) for its height. Open or
  closed, and how tall, are kept in the browser.
- **Reloading the page** keeps the results: the page asks Kit for every event of the session so far,
  the conversation's too.

**Fixed on 2026-11-20: cycles crashed Isaac Sim while a page was connected.** The stream's CUDA work
in Kit's process faulted the planner, cuMotion, whose data lives in CUDA managed memory. cuMotion
now plans in a process of its own, in every mode. The computation is the same, and so are the results.
`docs/web-stream-cumotion-crash.md` tells the whole story: the symptom, how it was narrowed down,
the cause and the fix.

**Fixed on 2026-11-20: the page lost the stream at the start of some cycles.** The plans made
there held up Kit for 5 to 6 s, sometimes more, and Kit sent no frame meanwhile; after about 7 s the
page lost the stream. Now the simulation pauses while a cycle waits for a plan, and Kit goes on
drawing frames, about 10 a second, of a still scene.

Tested on 2026-11-20, after that fix: 10 cycles with the page connected throughout, no disconnect,
and 9 to 18 frames a second while Kit waited for plans.

Accepted on 2026-11-20 with the wrist camera (`cell_app.py --web --perception camera`), every
control used from the page:
- Opened before Isaac Sim, the page connected once the stream was up.
- *Run 1 cycle* with the 2F-140 and the toy block: placed 2.0 mm from the target.
- Start pose 3, typed and sent: the block moved to it. The mug, chosen: placed 2.0 mm from the
  target at that pose.
- The RG2, chosen: the cell was built again for it, with the RG2's hand-eye calibration.
- *Run 5 cycles*, then *Stop after this cycle*: one cycle ran. It ended in a tracking failure on the
  approach, an outcome of that gripper and object, never run together before.
- The mouse wheel zoomed Kit's camera.
- A reload reconnected within 2 s, with every result. The next cycle placed the mug 15.1 mm from
  the target. Kit logged `NVST_R_BUSY` while the previous stream closed, and then connected.

No crash, and no Python error in Kit's log.

The camera menu, accepted on 2026-11-21 with the wrist camera:
- With the page connected, the menu listed Perspective, Top, Front, Right and WristCamera, on
  Perspective.
- Top, then WristCamera: the stream showed each. *Run 1 cycle* with the wrist camera; mid-cycle
  Perspective and back to WristCamera. The cycle placed the toy block 3.4 mm from the target.
- The RG2, chosen while on the wrist camera: once the cell was built again, the menu and the
  stream were still on the wrist camera, the RG2's.
- A reload: the menu came back on WristCamera, with the results.
- Front, and the wheel: it zoomed, slowly.

Again no Python error in Kit's log, only `NVST_R_BUSY` at the reload. Earlier, headless, two
cycles looking through the wrist camera gave the same perception results, to the last digit, as
three that looked through Perspective.

The unit, accepted on 2026-11-21 with the wrist camera:
- With the page connected: `unit m` under the camera menu, saying "Lengths in the stage are in
  metres (m)." on hover, and no `m` at the viewport's bottom left.
- The RG2 chosen, the cell built on a new stage: still `unit m`, and still no box.
- A reload: the same, with the results.

No Python error in Kit's log, only `NVST_R_BUSY` at the reconnects. Kit's own setting for the box
was left as it was, so it still shows in the window without `--web`.

Picking the place in the view, accepted on 2026-12-02 with the 2F-140 and the mug:
- Perspective, a click where the blue spot (0.50, 0.55) is: the place became (0.503, 0.548), the
  marker moved there, and the results list headed "…, to (0.503, 0.548)". The view did not move.
  *Run 1 cycle*: placed 0.3 mm from that target.
- Top, a click where the red spot (0.95, 0.05) is: (0.942, 0.047). *Run 1 cycle*: placed 0.1 mm
  from it.
- A click on the floor beside the table: refused, "(0.493, -1.058) is off the table or within 8 cm
  of its edge (…)". In Front: "the view does not look down on the table's top there". Esc gave up.
- Through Kit's Python server (`--dev`), the spots and a point, seen through Perspective and Top
  and put back on the table as a click there is, came back to the millimetre.

No Python error in Kit's log.

Telling the cell what to do, accepted on 2026-12-02 with the 2F-140, the mug and the toy block, and
the instruction service on Claude Opus 5.5 (effort low), a few seconds a reply:
- "把積木放到藍色標記上": "將把積木放到藍色標記上，請確認。", and *toy_block_6MPL7NVFVU to the
  blue spot*, confirmed: the block was swapped in, and placed 0.3 mm from the target.
- "now put the mug 10 cm to the left of the red marker": the mug to (0.950, 0.150), y being to the
  arm's left; confirmed: placed 0.4 mm from it.
- "放到那邊": asked back which spot, naming the three; "綠色標記": the mug to the green spot,
  dismissed, and nothing was run.
- A reload: the whole conversation back in the results list, in order with the cycles.

No Python error in Kit's log.

Tested on 2026-11-20, with the cell offering all six grippers: the page, opened before Isaac Sim,
connected once the stream was up (Kit was ready 40 s after launch) and showed the viewport and Kit's
status line; the mouse wheel zoomed Kit's camera; a reload reconnected in 32 s and got the state
again.

## Develop

```sh
npm test           # vitest: the link, the results list, and the contract with Kit's bridge
npm run build      # type-check, and bundle into dist/
```

- `src/App.tsx` lays the page out: the viewport, with its camera menu and legend, and the panel.
- `src/kit/`: the stream and the link to Kit. `streamer.ts` is the only file that uses NVIDIA's
  library; `link.ts` matches requests to answers; `useKit.ts` holds the link as React state (the
  stream's status, Kit's state, the events) and says hello once the stream is live; `protocol.ts`
  lists the messages, after `pick_place/web_bridge.py`; `keyboard.ts` keeps what is typed into the
  page out of the stream; `Viewport.tsx` draws the streamed video; `CameraMenu.tsx`, over it,
  switches the viewport's camera, and `Legend.tsx`, under the menu, names the stage's unit;
  `PickLayer.tsx`, over the video while the place is picked in it, takes the click, and `viewPoint.ts`
  finds where the click falls in Kit's picture, leaving out the bars beside it.
- `src/cell/`: `Panel.tsx` draws Kit's state and asks Kit to act; `results.ts` turns Kit's events
  into the results list, by the rules of Kit's panel. With an instruction service, `Conversation.tsx`
  draws the Conversation tab, the scene card and the chat, and `chat.ts` turns the conversation's
  events into the chat's lines.
- `src/cell/contract.json` is one session of messages recorded from the real bridge and controller
  (with the tests' fake cell); `contract.test.ts` plays it through the page's link and checks every
  state, event and answer against `protocol.ts`, field by field. The Python test that writes it
  fails when the bridge's messages change; then write it again and run the page's tests:

  ```sh
  python pick_place/tests/test_web_contract.py --write    # from the repo
  cd web && npm test
  ```
- Kit renders at its own size (1280 × 720 by default), which the page scales to fit. The library's
  `fitStreamResolution` is left out: it kept the stream from connecting.
