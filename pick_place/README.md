# Pick-and-place cell

Step 3 of the project: a robot arm uses the grasp matrix's results. A UR10 with a Robotiq 2F-140
on its flange (the best gripper in the matrix) picks a scanned object off a table and puts it on a
marked place spot. The grasp comes from the matrix's robust grasps for that object, and cuMotion
plans the motions. Isaac Sim's window shows the cell by default.

Step 4 adds a depth camera on the wrist: the robot then finds the object itself instead of being
told where it is by the simulation ([Step 4](#step-4-the-wrist-camera-eye-in-hand) below). Step 5
runs the perception as a ROS 2 node, with Isaac Sim as the robot ([Step 5](#step-5-ros-2) below,
and `ros2_ws/README.md`).

All results are **simulated**, like the grasp matrix's.

## Running it

```powershell
# watch it: opens Isaac Sim's window, runs 3 cycles, closes (add --keep-open to keep the window)
C:\issacsim-6-2\python.bat pick_place\run_cell.py --object mug_A07RDPW843
# headless, more cycles
C:\issacsim-6-2\python.bat pick_place\run_cell.py --object mug_A07RDPW843 --cycles 10 --headless
# put it somewhere else: another spot (blue, red), or any point on the table, x,y in metres
C:\issacsim-6-2\python.bat pick_place\run_cell.py --object mug_A07RDPW843 --place blue --headless
C:\issacsim-6-2\python.bat pick_place\run_cell.py --object mug_A07RDPW843 --place 0.6,0.0 --headless
# several objects, one after another, then the report
.venv\Scripts\python.exe pick_place\run_batch.py --objects toy_block_6MPL7NVFVU,mug_A07RDPW843 --cycles 6
.venv\Scripts\python.exe pick_place\report.py
```

To choose the object in a window instead, run cycles one at a time and switch objects without
restarting, use `cell_app.py` (see [The interactive window](#the-interactive-window)).

Set `OMNI_KIT_ACCEPT_EULA=YES` first, and close large programs (Chrome) before long runs: memory is
the tight resource on this machine. A batch of 20 or more Isaac Sim runs has twice used up the
memory: the system's committed memory had grown 10 to 17 GB beyond what all processes held, and
stayed so after Kit exited; a restart freed it. What holds it is not known yet (not a process, nor
the kernel's pools or the GPU's shared memory). After a restart, 8 runs added 1.2 GB.
`--capture <folder>` saves a picture of the window after each phase. Another gripper from the matrix can be given with `--gripper` for objects where it has robust
grasps; only the 2F-140 has been run in batches, the others through a few trial cycles (see
[Other grippers](#other-grippers-first-trials-2026-11-14)). `CELL_DEBUG_STEPS=N` prints joint
tracking and contacts for the first N steps of every move.

| File | What it does |
|---|---|
| `cell.py` | Builds the cell: table, UR10, gripper mounted on the flange, object, place marker (moved to where the object is to go) |
| `cell_layout.py` | Where things are on the table, without Kit: the table, the pick spot, the named place spots, and which free points the object may be put down on (`--place`; tests: `tests/test_cell_layout.py`) |
| `planner.py` | Motion planning, as Kit's processes use it: hands everything to the planning process (cuMotion must not run in Kit's process: `docs/web-stream-cumotion-crash.md`) |
| `cumotion_planner.py`, `planner_process.py` | cuMotion's trajectory optimizer (the UR10 plus collision spheres for the gripper, box obstacles), and the process it runs in (tests: `tests/test_planner_process.py`) |
| `controller.py` | One pick-and-place cycle as a phase machine, stepped once per physics step; the simulation pauses while it waits for a plan |
| `run_cell.py` | Runs cycles and stores them in `results/pick_place.sqlite` |
| `cell_app.py` | The cell in a window: choose the gripper and the object, run cycles one at a time (results in `results/pick_place_interactive.sqlite`) |
| `cell_control.py` | The window's rules without Kit: choices, running and stopping, what it says; the panel draws its state and events (tests: `tests/test_cell_control.py`) |
| `web_bridge.py` | The window's controller for a web page: the page's requests in, events and state out, over JSON messages (no Kit; tests: `tests/test_web_bridge.py`) |
| `conversation.py` | The web page's conversation with the cell, for `cell_app.py --web --instructions <url>`: what the operator says goes to `instruction_server.py` with the scene as it is now, and a move read there is run, one cycle with the planner, once confirmed, the object taken from its start spot or, with `--perception truth` or `camera`, from where the move before left it (no Kit; tests: `tests/test_conversation.py`, a stand-in for the service) |
| `livestream.py` | `web_bridge.py` on Kit's stream, for `cell_app.py --web`: turns on the WebRTC stream and its messaging (Kit only) |
| `remote_python.py` | Kit's Python from outside while the cell runs: `cell_app.py --dev` turns on Isaac Sim's Python server, and the script sends it code (the client needs only the standard library; tests: `tests/test_remote_python.py`) |
| `viewport_cameras.py` | The viewport's cameras for the web page, which has no Kit menus: which there are, which one it looks through, switching; and the stage's unit, for the page's legend (`KitViewport` in Kit; tests: `tests/test_viewport_cameras.py`) |
| `cell_session.py`, `cell_args.py` | The cell set up for running cycles, and the options, shared by `run_cell.py` and `cell_app.py` |
| `run_batch.py`, `report.py` | Several objects headless; `results/pick_place_summary.md` |
| `run_study.py`, `study.py` | A study: every combination of the settings in a spec file, headless, ranked and compared cycle by cycle with the study's previous run; `results/studies/<name>-<run>.html` (see [Studies](#studies); tests: `tests/test_study.py`) |
| `studies/` | Spec files; `benchmark.toml` is the cell's benchmark |
| `scene_camera.py`, `recorder.py` | `--record`: each cycle as an episode for imitation learning, from a fixed third-person camera (see [Recording episodes](#recording-episodes); tests: `tests/test_recorder.py`, need numpy) |
| `show_episode.py` | A recorded episode's summary, and its frames as a captioned GIF beside it |
| `export_lerobot.py` | Recorded episodes as a LeRobot dataset, to fine-tune a VLA on (run with `.venv-vla`; see [Exporting for LeRobot](#exporting-for-lerobot); tests: `tests/test_export_lerobot.py`) |
| `lerobot_server.py` | A LeRobot checkpoint (SmolVLA fine-tuned on the demonstrations, or any policy LeRobot trains) as a policy server for `--policy <url>` (run with `.venv-vla`; see [Driven by a policy](#driven-by-a-policy); tests: `tests/test_lerobot_server.py`) |
| `policy_cycle.py`, `policy.py`, `policy_rules.py` | `--policy`: a cycle driven by a policy from the scene camera instead of the planner; the policy server protocol and the replay policy; the safety shell and the outcomes (see [Driven by a policy](#driven-by-a-policy); tests: `tests/test_policy.py`, need numpy) |
| `instruction_server.py` | What the operator says ("put the mug on the blue marker", in any language) as one place move checked against the scene, or a question back: a local service that asks Claude, keeping a conversation per page (run with `.venv`, which has `anthropic`; the key from `ANTHROPIC_API_KEY`, in the environment or in `.env` at the repository's root, which git ignores; without one it does not start; the web page talks to it through `conversation.py`; tests: `tests/test_instruction_server.py`, a stand-in for Claude, no key) |
| `cell_db.py` | Database schema, and reading robust grasps from the grasp matrix |
| `camera_model.py` | Step 4. The wrist camera's optics, its mount on each gripper, look pose and simulated stereo depth (no Isaac Sim needed) |
| `wrist_camera.py` | Step 4. The camera in the stage, and the object's model points from its mesh |
| `perception.py` | Step 4. The object's pose from one depth image (no Isaac Sim needed) |
| `handeye.py` | Step 4. Hand-eye calibration with a ChArUco board, per gripper; `results/perception/handeye.json` (2F-140), `handeye_<gripper>.json` |
| `capture_views.py`, `perception_eval.py` | Step 4. Save the camera's view of each start pose; measure the perception on them offline |

### Studies

A study runs every combination of the settings in a spec file, one headless Isaac Sim process per
combination (a *candidate*), and reports them ranked, with the share placed and its 95% interval,
and compared with the study's previous run:

```powershell
.venv\Scripts\python.exe pick_place\run_study.py plan pick_place\studies\benchmark.toml   # what it would run, and how long
.venv\Scripts\python.exe pick_place\run_study.py run pick_place\studies\benchmark.toml
.venv\Scripts\python.exe pick_place\run_study.py report 3 --baseline 2   # a report again, against another run
.venv\Scripts\python.exe pick_place\run_study.py run pick_place\studies\smolvla_wrist_rtc.toml --window   # with Isaac Sim's window, to watch
```

`--window` opens Isaac Sim's window for each candidate. Windowed runs need not repeat headless ones
(see [The interactive window](#the-interactive-window)), so the measured results are the headless
runs'.

A spec is a TOML file: `[fixed]` settings for every candidate and `[variables]`, lists whose every
combination is a candidate. The keys are `run_cell.py`'s options with underscores (`gripper`,
`object`, `seed`, `cycles`, `perception`, `look_first`, `arm_window`, `grasp_order`, `policy`, ...; `study.OPTIONS`); gripper, object, seed
and cycles must be given, so the spec says everything that decides its results.
`studies/benchmark.toml` is the cell's benchmark: the five batch objects with the 2F-140, the pose
from the simulation and from the camera, ten cycles each (100 cycles, about 45 minutes).

The runs go to `results/pick_place.sqlite` as usual, and the study links them: `study_runs` holds
the spec, its hash, the git commit and whether tracked files differed from it; `study_items` holds
each candidate's cell run, or that it did not finish (its log is in `results/logs/`). The report,
`results/studies/<name>-<run>.html`, has the same content as JSON next to it.

The comparison goes cycle by cycle: a cycle index has the same start pose in every run with the
same seed. It counts the cycles placed before and not now, and the other way, and calls a candidate
(or the study as a whole) worse or better only when the exact McNemar test gives p < 0.05; *changed*
means some cycles changed, but no more than chance would explain. That matters with the camera: run
again with the same settings, the benchmark's camera candidates changed on 3 of 50 cycles (runs 7-11
against 22-26: one cycle worse, two better), while the pose from the simulation repeated every
outcome (runs 17-21 against 27-31, with `--look-first --no-slip-correction`).

The report also shows the camera's pose estimates (centre, rotation and ADD-S error against the
true pose, look and compute times) and why each cycle failed: with the camera, against the
perception when it found nothing or its pose was off by more than 5 mm ADD-S (placed cycles have
all been within 1.4 mm), otherwise after a right pose (the grasp, the hold or the motion).

The first run of the benchmark (study run 1, 2026-11-28, `results/studies/benchmark-1.html`):

| Pose from | Placed | Against the earlier batches |
|---|---|---|
| simulation | 43/50 | the same as runs 1-5 (2026-11-09) in every cycle, down to the grasp chosen |
| camera | 47/50 | as runs 22-26 (2026-11-10), but for three beer stein cycles: one worse, one better, one failing differently (changed, p = 1) |

So the cell behaves as it did before the planner moved to a process of its own (2026-11-20). Every
failure came after a right pose: the camera's estimates were within 1.4 mm ADD-S in all 50
cycles, and its three failures, all the beer stein's, slipped in the hand (24 and 38 mm) or missed
the tool target on the way down. The simulation's seven were four start poses the arm could
not reach with any robust grasp (the mug, the beer stein, two of the lemon's), two beer stein drops
and one misplaced toy block.

The baseline is the latest finished earlier run of the same study unless `--baseline` names one (or
`none`). The exit status says how it went: 0; 1 when a candidate or the whole study did worse than
the baseline; 2 when a candidate did not finish; 3 for a bad spec or arguments.

### Recording episodes

`--record <folder>` (run_cell.py, and the window) saves each cycle as an episode for imitation
learning, the data a vision-language-action model is fine-tuned on:

```powershell
C:\issacsim-6-2\python.bat pick_place\run_cell.py --object mug_A07RDPW843 --cycles 10 --headless --record results/episodes
```

A fixed camera in front of the table (`scene_camera.py`: 256 x 256, 47 degrees across, both spots
and the gripper's whole path in view) and the wrist camera (its colour image at half its
resolution, 320 x 200: the object between the fingers as they close) are read `--record-hz` times a
simulated second (10 by default), with the arm's joints, the gripper's closure, the tool's pose and
the commands. The wrist camera's housing is visual only, so the cell's physics and its planner's
model are as without it in the simulation's pose mode. One file
per cycle, `<object>_s<seed>_c<cycle>.npz`, with the instruction in words ("pick up the mug and
put it on the place marker"), the outcome and the camera's placement; `recorder.py`'s docstring
lists the arrays. Frame k's action is the command in force at frame k + 1, what the arm is to do
over the next tenth of a second: the command in force at frame k itself equals the joints already
reached (the drives track it within a step), and would teach a policy to stay where it is.

Recording changes no result: two recorded toy block cycles came out as cell run 50's in every
column (grasp, cycle time, place error, slip), with both cameras. A cycle of 11 to 15 s is 110 to
150 frames, 8 to 9 MB compressed.

`studies/demos.toml` records the demonstrations for fine-tuning: the planned cycle on the five
batch objects, ten cycles on each of six seeds the benchmark (seed 1) does not use, so a model
trained on them is tested on start poses it has not seen (300 cycles, about 3 hours, into
`results/episodes/demos_forward`), the arm kept to its home configuration (see the end of
[A cycle](#a-cycle)). Only the placed cycles are for training. Run 3 (2026-11-30, 247/300 placed)
planned with the full joint ranges, into `results/episodes/demos`.

With the window (2026-11-30 to 12-01) the 300 cycles took four study runs, because the machine
twice ran short of memory and the runs were stopped: run 5 (the first 21 candidates), run 6 (the
beer stein's seed 5), and runs 7 and 8 the rest, from spec files listing only those candidates (the
same settings). 267/300 placed, against 247 with the full ranges:

| Object | Placed (window) | Placed (full ranges, run 3) |
|---|---|---|
| mug | 60/60 | 56/60 |
| lemon | 57/60 | 41/60 |
| toy block | 53/60 | 49/60 |
| jar | 50/60 | 53/60 |
| beer stein | 47/60 | 48/60 |

No cycle was unreachable (29 were with the full ranges). Every cycle grasped with the arm in its
home configuration, and no frame of any of the 300 has a joint outside the window. The 33 failures:
15 tracking (the tool fell behind a planned path), 14 dropped in transport, 3 misplaced, 1 dropped
in the lift.

To look at an episode (Isaac Sim's Python for numpy and Pillow; Isaac Sim itself is not started):

```powershell
C:\issacsim-6-2\python.bat pick_place\show_episode.py results\episodes\mug_A07RDPW843_s1_c0.npz
```

It prints the outcome, the instruction, the frames, when the gripper command changes and how far
the actions lead the joints (0.02 to 0.04 rad per frame at the median in the toy block's cycles; 0
everywhere would mean the actions only repeat the state), and writes the frames as a GIF beside the
episode, each captioned with its time, the gripper's closure and the command.

### Exporting for LeRobot

`export_lerobot.py` turns recorded episodes into a [LeRobot](https://github.com/huggingface/lerobot)
dataset, the format SmolVLA and LeRobot's other policies are trained from. It runs in a Python of
its own with torch and LeRobot, `.venv-vla` (not in git), set up with uv:

```powershell
uv venv .venv-vla --python 3.12
uv pip install --python .venv-vla\Scripts\python.exe "lerobot[smolvla,training]==0.7.0" "torch==2.14.1+cu130" "torchvision==0.29.1+cu130" --extra-index-url https://download.pytorch.org/whl/cu130 --index-strategy unsafe-best-match
.venv-vla\Scripts\python.exe pick_place\export_lerobot.py results\episodes\demos --out results\lerobot\demos
```

torch comes with its own CUDA libraries (13.0 here, for the RTX 5070's Blackwell GPU): it needs
only a recent enough driver, not the CUDA toolkit installed on the machine. Pinning torch keeps uv
from taking PyPI's CPU build to satisfy LeRobot.

Each frame has both cameras (as videos), `observation.state` (the six joints, then the gripper's
closure), `action` (the joint targets for the next frame, then the gripper command) and the
instruction as its task, at the recording's 10 frames a second. Only the placed cycles go in
(`--outcomes` to choose others). A cycle's frame at t = 0 is left out: it is taken right after the
scene is reset for the next cycle, before the renderer has drawn it, and both cameras show the
viewport's grid in it. `episodes.json` beside the dataset says which recorded file each episode
came from.

The first export (the 247 placed cycles of demos run 3, full joint ranges): 37,057 frames, 0.10
GB, in 31 minutes, mostly video encoding. Read back, the states and actions match the recordings
to 1e-7, and the images to 36 dB PSNR at worst (41 dB at the median).

The demos with the arm window (`results/lerobot/demos_forward`, the 267 placed cycles): 29,237
frames, 0.09 GB, in 36 minutes, read back as exactly. The cycles are shorter (110 frames on average,
150 before), and the joints vary far less across the dataset: the spread (standard deviation) of
the base's angle is 0.38 rad instead of 1.76, the elbow's 0.30 instead of 1.58. Only wrist 3 still
varies as much (1.2 rad), with the object's yaw, as it should.

### Fine-tuning SmolVLA

[SmolVLA](https://huggingface.co/lerobot/smolvla_base) (450M parameters) is fine-tuned on the
dataset with LeRobot's own trainer, in `.venv-vla`. It starts from `lerobot/smolvla_base` (0.9
GB, downloaded once into the Hugging Face cache):

```powershell
$base = .venv-vla\Scripts\python.exe -c "from huggingface_hub import snapshot_download; print(snapshot_download('lerobot/smolvla_base'))"
.venv-vla\Scripts\lerobot-train.exe --policy.path=$base --policy.load_vlm_weights=false --policy.push_to_hub=false `
  --dataset.repo_id=local/pick_place_demos --dataset.root=results/lerobot/demos_forward --dataset.video_backend=pyav `
  --rename_map='{\"observation.images.scene\": \"observation.images.camera1\", \"observation.images.wrist\": \"observation.images.camera2\"}' `
  --batch_size=32 --steps=20000 --save_freq=2500 --seed=1000 --output_dir=results/policies/smolvla_forward
```

(The backslashes before the quotes are for Windows PowerShell 5.1, which drops bare quotes inside a
native command's argument; PowerShell 7 needs them without.)

- **What is trained.** SmolVLA is a vision-language model (SmolVLM2, its first 16 layers) that
  reads both images, the instruction and the joints, and an action expert (100M parameters) that
  produces the next 50 actions (5 s) by flow matching: from noise, in 10 steps, attending to the
  language model's features. Only the action expert and the projections in and out of it are
  trained; the vision encoder and the language model stay as they are (smolvla_base's defaults).
  States and actions are normalised with the dataset's mean and spread.
- **The cameras.** smolvla_base was trained with three camera slots (`camera1` to `camera3`);
  `--rename_map` puts the scene camera in the first and the wrist camera in the second, and the
  third is left empty. The checkpoint saves the renaming in its preprocessor, so
  `lerobot_server.py` sends the dataset's names unchanged.
- **Without the language model's 2 GB.** smolvla_base's config loads SmolVLM2's weights (2 GB)
  before its own, which then replace them: its checkpoint holds every weight it uses, the 16
  language-model layers included. `--policy.load_vlm_weights=false` skips that load; built that way
  the policy's 500 tensors all come from smolvla_base's file, identical (checked). Only SmolVLM2's
  config, tokenizer and image processor are downloaded (a few MB).
- **On Windows**, `--policy.path=lerobot/smolvla_base` fails (LeRobot 0.7.0 turns it into a path,
  `lerobot\smolvla_base`, which is not a repo id), hence the local folder.
- **Cost on the RTX 5070** (12 GB): 0.95 s a step at batch 32, 8 to 9 GB of GPU memory, the GPU at
  100% (reading the videos keeps up with 4 workers). 20,000 steps, about 22 passes over the 29,237
  frames, take 5.3 hours. Each checkpoint is 1.6 GB (the policy 1.2, the optimizer's state 0.4).
  Nothing else can use the GPU meanwhile: Isaac Sim does not fit beside it.

The first run (2026-12-01, `results/policies/smolvla_forward`, 5 h 18 min): the training loss went
from 1.6 to 0.06 in 7,000 steps and ended at 0.030, about flat over the last 3,000; the gradient's
norm from 8.4 to 0.64. It is measured on the training frames only, so it says the
demonstrations are imitated closely, not that the cycles will succeed; the study
`studies/smolvla.toml` measures that, on the benchmark's start poses (seed 1, which no
demonstration used).

The evaluation (study run 9 of `smolvla`, 2026-12-01, `results/studies/smolvla-9.html`; the
checkpoint at 20,000 steps served with `--steps 10`, code at dad3e72): **20/50 placed**, against the
planner's 44/50 on the same start poses (benchmark run 4, pose from the simulation).

| Object | SmolVLA | Planned (run 4) |
|---|---|---|
| mug | 6/10 | 10/10 |
| jar | 6/10 | 10/10 |
| lemon | 5/10 | 10/10 |
| beer stein | 2/10 | 4/10 |
| toy block | 1/10 | 10/10 |

The policy does the whole cycle from the cameras and the joints alone: it reaches, grasps, carries,
lets go and goes back home. Where it falls short (from the recorded episodes,
`results/episodes/smolvla_forward_eval`):

- **Precision.** The placed cycles end a median 9.2 mm from the target (the planner's under 1.5
  mm); 14 cycles put the object down a median 27 mm off (misplaced), and 2 grasps never lifted it.
- **Wrist 3 turned too fast** (9 safety stops: 3.2 to 4.8 rad/s against the limit of 3.14; no
  demonstration goes above 1.6). Eight of them came 1.2 to 1.5 s into the cycle, where one chunk
  starts turning wrist 3 one way and the next turns it back the other way. The demonstrations give
  it reason to hesitate: the grasp the matrix picks, and with it wrist 3's angle at the grasp, jumps
  by more than 1.5 rad between objects turned to nearly the same yaw, 2 to 16 times per object
  (the gripper is symmetric, so a grasp and the same grasp turned half a turn both work). The arm
  window removed that kind of choice for the arm's configuration; the grasp still has it.
- **The table** (5 safety stops, all with the toy block, the lowest grasp: the planned tool comes
  down to 160 to 185 mm, and one or two centimetres lower the fingers would reach the table).
- **The done rule never fired**, so all 50 cycles ran to 40 s and their cycle times mean nothing.
  Back home after letting go, the targets still move 9 mrad an action (median; 19 at the 90th
  percentile, from one sampled chunk to the next and within a chunk alike), against the rule's 2
  mrad. They do stay at home: 11 mrad from it at the median. The server now ends a cycle once the
  targets are back near where it started (see [Driven by a policy](#driven-by-a-policy)).

The second round (2026-12-01, the same checkpoint and start poses, the new done rule) tried what
the wrist's reversals pointed at, how one chunk follows the next:

| Study run | Server | Placed | Misplaced | Wrist-3 stops | Other stops | Placed cycle, median | Placed, error median |
|---|---|---|---|---|---|---|---|
| 10, `smolvla` | `--steps 10` | 22/50 | 14 | 9 | 4 | 10.6 s | 12.2 mm |
| 11, `smolvla_rtc` | `--steps 10 --rtc` | 28/50 | 7 | 8 | 1 | 10.1 s | 9.1 mm |
| 12, `smolvla_steps50` | `--steps 50` | 18/50 | 16 | 10 | 0 | 10.3 s | 11.3 mm |
| 4, the planner | | 44/50 | 0 | | | 9.4 s | 0.6 mm |

- **The done rule fired** in every placed or misplaced cycle, so the cycle times now mean
  something: about a second longer than the planner's. (The other stops: wrist 2 twice and the
  table twice in run 10, the table once in run 11.)
- **Real-time chunking** placed the most, mainly by misplacing fewer (7 against 14), with the toy
  block at 6/10 against 3. On 50 cycles a run, 28 against 22 is within the noise (the difference's
  95% interval is about ±19 points), so it is a lead, not a result.
- **Playing the whole chunk** (`--steps 50`) placed the fewest: five seconds without looking cost
  precision (16 misplaced, 4 dropped).
- **The wrist's fast turns are inside the chunk, not between chunks.** They came 1.1 to 1.7 s in
  with every setting: with `--steps 50`, 7 of the 10 within the first chunk itself (its actions 12
  to 17), where no chunk follows another; with `--rtc`, all 8 although each chunk was steered towards
  the last. Sampled offline from the cycles' first observation (the arm at home), 171 of 400 first
  chunks turn wrist 3 faster than 3.14 rad/s somewhere, mostly 0.7 to 1.4 s in; 30 denoising steps
  instead of 10 bring that to 128 of 400. Where the chunks end up, wrist 3 is spread from 2 rad one
  way to 2 rad the other: the two grasps half a turn apart, mixed within one sampled trajectory.

The third round (2026-12-02) went at the cause: the demonstrations recorded again with the grasp
wrist 3 turns least to (`--grasp-order wrist`, see [A cycle](#a-cycle);
`studies/demos_wrist.toml`, study run 13, the same objects, yaws and window). **281/300 placed**
(267 before). Wrist 3 at the grasp now jumps by more than 1.5 rad between neighbouring yaws 5 times
over the five objects, against 44, and stays within 0.6 to 1.1 rad of home (2.2 to 3.1 before);
turning less, a demonstration is about 10% shorter (100 frames against 110). Exported
(`results/lerobot/demos_wrist`, 281 episodes, 28,145 frames) and fine-tuned the same way
(`results/policies/smolvla_wrist`, 20,000 steps, 5 h 24 min, the loss down to 0.03 as before), then
evaluated on the first round's start poses with `--steps 10` (`studies/smolvla_wrist.toml`, study
run 14): **35/50 placed**.

| Object | Run 14, `demos_wrist` | Run 10, `--steps 10` | Run 11, `--rtc` | Planned (run 4) |
|---|---|---|---|---|
| mug | 10/10 | 5/10 | 6/10 | 10/10 |
| jar | 8/10 | 6/10 | 7/10 | 10/10 |
| lemon | 7/10 | 3/10 | 3/10 | 10/10 |
| beer stein | 6/10 | 5/10 | 6/10 | 4/10 |
| toy block | 4/10 | 3/10 | 6/10 | 10/10 |
| **all** | **35/50** | 22/50 | 28/50 | 44/50 |

- **No wrist-3 stop** (9 in run 10). At the grasp wrist 3 is a median 0.25 rad from where the cycle
  started (1.08 in run 10) and never more than 0.9 (11 of run 10's cycles were over 1.5); its
  fastest turn in a cycle is a median 1.4 rad/s (1.9), over 2 rad/s in 3 cycles (22).
- **Against run 10, 13 more placed**: +26 points, 95% interval +7 to +45, so a result, not a lead,
  and the only change was the demonstrations. Against run 11's real-time chunking +14 (−5 to +33),
  within the noise, and run 14 had none.
- **Faster, not more precise.** The placed cycles take a median 8.8 s, under the planner's 9.4 (the
  shorter demonstrations); they end a median 10.5 mm from the target, about as before, and 6 cycles
  misplaced the object (median 25 mm off).
- **The table is what stops it now**: 6 of the 7 safety stops, 5 of them with the toy block (3 of
  those 2.5 s in, going down 11 to 15 mm too far towards the grasp), plus wrist 1 once (one action
  at 17.8 rad/s, the lemon). The toy block, the lowest grasp, placed the fewest again.

The same checkpoint with real-time chunking (`studies/smolvla_wrist_rtc.toml`, study run 16, run
with `--window` to watch it; study run 15 was stopped before its first candidate): **36/50 placed**
(mug 9, jar 10, lemon 8, beer stein 4, toy block 5).

- **Real-time chunking adds nothing measurable here**: one more than run 14 (+2 points, 95%
  interval −16 to +20). With the old demonstrations it led by 6; with these, the chunks have less to
  disagree about. Against run 11, the old demonstrations with it, +16 (−3 to +35). There was little
  for it to smooth in any run: where one chunk hands over to the next, the largest joint's target
  moves a median 24 to 35 mrad, 1.2 to 1.4 times a step inside a chunk, and real-time chunking took
  that down by only 1.6 to 2.5 mrad (runs 14 to 16, 10 to 11). The simulation waits for the policy, so
  the delay it is built for is not there either.
- **Fewer stops, more misplaced**: 3 safety stops, all the toy block 1 to 3 mm into the table (7 in
  run 14), but 9 misplaced (median 49 mm off) against 6. No wrist-3 turn over 2 rad/s in any cycle.
- The placed cycles take a median 8.5 s and end a median 7.9 mm from the target.
- Windowed runs need not repeat headless ones (see [Studies](#studies)), so set against the
  headless runs this one carries that too.

Next: the place, the one thing no round has moved: 8 to 12 mm off when placed (the planner's 0.6),
and 6 to 16 cycles a run misplaced. Then the beer stein, the planner's hardest too: 6 and 4 placed
in the last two runs.

### Driven by a policy

`--policy` hands the arm to a policy, the way a vision-language-action model drives it: from home,
the policy sees the scene camera's and the wrist camera's images, the arm's joints, the gripper and
the instruction, and
says where the joints are to be a tenth of a second later and whether the gripper is to close
(`policy_cycle.py`). Nothing of the planned cycle is used, no grasp matrix and no planned motion,
so the two can be compared on the same start poses:

```powershell
C:\issacsim-6-2\python.bat pick_place\run_cell.py --object toy_block_6MPL7NVFVU --cycles 2 --headless --policy replay:results/episodes
```

- **The protocol** (`policy.py`): the policy is a local HTTP server taking JSON, so it can run in
  a Python of its own (a VLA model needs torch, which Isaac Sim's Python has not got) or on another
  machine; `--policy http://host:port` uses one. The simulation is paused while the cycle waits for
  an answer, as it is while a planned cycle waits for a plan, so a slow policy changes nothing in
  the physics. A policy may answer with several actions (a chunk), played a tenth of a second each.
- **The safety shell** (`policy_rules.check_action`): an action outside the UR10's joint limits,
  faster than its joint speed limits, or putting any of the gripper's collision spheres below the
  table's top stops the cycle (`safety_stop`) with the arm held where it is.
- **The outcomes** (`policy_rules.judge`): a policy has no phases to name a failure by, so the
  outcome comes from what the object and the gripper did: placed and misplaced as for a planned
  cycle, `dropped` (lifted, then came to rest away from the place spot), `missed` (the gripper
  closed, the object never rose), `timeout` (still holding it at the end, or never closed the
  gripper). The cycle ends when the policy says it is done or after `--policy-max-s` (40 s).
- **The replay policy** (`replay:<folder>`) plays recorded episodes back by object, seed and cycle.
  It checks the protocol, the timing and the action definition: played back, an episode must come
  out as the planned cycle it was recorded from did. The toy block's two cycles did (placed, then
  misplaced, the gripper closing and opening at the recorded times); not to the millimetre (placed
  5.6 mm from the target, not 0.4; misplaced 64 mm away, not 105 mm and tipped over), since the
  replay moves in straight joint steps between tenth-of-a-second waypoints where the planned cycle
  followed its trajectory every physics step, and its gripper command takes effect at the start of
  an interval.
- **A trained policy** (`lerobot_server.py`, in `.venv-vla`): serves a checkpoint `lerobot-train`
  saved (its `pretrained_model` folder; the policy's type is read from its config):

  ```powershell
  .venv-vla\Scripts\python.exe pick_place\lerobot_server.py <checkpoint>\pretrained_model --port 8765
  C:\issacsim-6-2\python.bat pick_place\run_cell.py --object toy_block_6MPL7NVFVU --cycles 2 --headless --policy http://127.0.0.1:8765
  ```

  What the cell sends becomes the dataset's features (as `export_lerobot.py` names them), so the
  model sees what it was trained on; an image of another size than the training's is refused. Each
  request predicts a chunk and sends its first `--steps` actions (by default the policy's own
  `n_action_steps`); the gripper closes where the action's last value is above 0.5. `--rtc`
  (real-time chunking, guided, for a policy that has it, SmolVLA among them) steers each new chunk,
  while it is sampled, towards what was left of the last one, so the arm goes on the way it was
  going where one chunk follows another instead of the next sample picking afresh. A model never
  says it is done, so the server does: once the gripper has closed and opened again and the joint
  targets have then stayed back where the cycle started (every joint within `--home-rad`, 0.05 rad,
  for `--home-s`, 0.5 s), as the planned cycle ends at home. Without that every cycle would run to
  `--policy-max-s`, and its cycle time would mean nothing. An earlier rule wanted the targets
  standing still (2 mrad an action) and never fired with the fine-tuned SmolVLA: back home, its
  targets keep moving about 9 mrad an action, within about 11 mrad of home. Replayed over that
  evaluation's 50 recorded cycles, the start-pose rule fires in all 34 placed or misplaced ones, 8.6
  to 18.6 s in, and never before the release. Tested with a stand-in model, and with
  a tiny ACT checkpoint made with random weights and served on the CPU.

A study compares them with a variable: `policy = ["planned", "replay:results/episodes"]`.

### The interactive window

```powershell
C:\issacsim-6-2\python.bat pick_place\cell_app.py                         # pose from the simulation
C:\issacsim-6-2\python.bat pick_place\cell_app.py --perception camera     # from the wrist camera (step 4)
# step 5: start the locator first (ros2_ws\README.md), and set RMW_IMPLEMENTATION=rmw_fastrtps_cpp
C:\issacsim-6-2\python.bat pick_place\cell_app.py --perception ros
C:\issacsim-6-2\python.bat pick_place\cell_app.py --web                   # no window: the viewport streamed for a web page
C:\issacsim-6-2\python.bat pick_place\cell_app.py --dev                   # with any of these: Kit's Python, from outside
```

Isaac Sim opens with a *Pick-and-place cell* panel (a tab next to *Property*): a gripper list, an
object list, the start pose number, the place, *Run 1 cycle*, *Run 5 cycles*, *Stop after this
cycle*, the cycle's latest step, and the results so far. Choosing another object swaps it in the
stage while the simulation is stopped; the arm, camera, planner and ROS 2 bridge stay as they are.
The start pose is seeded, as in the batch runs: start pose 3 is the batch's cycle index 3 (logged
there as cycle 4/10). Changing the number moves the object to that start, so it can be seen before
running.

The place is where the object is put down: a spot (green, as in the batch runs, blue or red), or a
point on the table given by x and y in metres (x forward from the arm's base, y to its left; clear
of the table's edge and of the base, as `--place` takes it). The place marker moves there, and the
results list starts a heading that names the place; `--place` chooses the first one.

Choosing another gripper builds the cell again on a new stage, which takes a few seconds: the
gripper is merged into the arm's articulation, and the planner's collision model of it changes. The
object stays if the new gripper has robust grasps for it, otherwise the list's first object is
taken. With the camera, each gripper carries it at its own place and has its own hand-eye
calibration (see [the camera](#step-4-the-wrist-camera-eye-in-hand)); a gripper without one is marked
in the list and cannot be chosen. With `--perception ros` the gripper stays the one given with
`--gripper`, because the locator's camera mount comes from its launch file; at start-up the cell checks
that the locator's mount is this gripper's calibration.

The gripper list offers every calibrated gripper of the grasp matrix, the object list every object
with robust grasps for the chosen gripper, and marks the ones run in batches (the five, with the
2F-140). The others were never run through whole batches: some are larger than the area the camera
searches (0.18 m around the pick spot), and some have only one or two robust grasps, which the arm
cannot reach from many start poses.

The options are `run_cell.py`'s (`--perception`, `--look-first`, `--gripper` for the gripper to start
with, ...), plus `--grippers` and `--objects` to offer fewer, and `--script` to run steps as if
clicked (for tests and demos; see the file's docstring). Results go to
`results/pick_place_interactive.sqlite`, not the batch database. Each object's resting pose on the
grasp matrix's table is found by letting it settle, which needs a stage of its own and so cannot
happen once the cell is built: the first start settles every object offered, for every gripper, and
keeps the poses in `results/cell_rest_mounts.json`, and later starts read the file. With
`--perception ros`, the object's model is written to `results/perception/models` for the locator if
it is not there yet.

`--web` runs Isaac Sim without its window and streams the viewport over WebRTC (signalling on
49100/TCP, media on 47998/UDP), for a web page that draws the panel itself (`web/`, see its README):
`web_bridge.py` answers the page, and `livestream.py` puts it on the stream. The log says when the
page can connect. Kit's own panel runs too, hidden with the rest of Kit's UI
(`--/app/window/hideUi=false` streams it with the viewport); both draw the same controller, so they
agree. Having no Kit menus, the page switches the viewport's camera through `viewport_cameras.py`,
and names the stage's unit itself, so the stream leaves out Kit's unit box (the `m`). With
`--instructions <url>`, the URL of a running `instruction_server.py`, the page also takes a
sentence ("put the mug on the blue marker", in any language): Claude reads it, and the move it
reads is run, one cycle (or a plan of moves in order, one cycle each), once the operator confirms
it (`conversation.py`). The controls and the conversation never act at once: while Claude reads,
or confirmed moves run, the controls (Kit's panel's too) are off, and while cycles run from the
controls nothing can be said.
Kit streams to one page at a time. Until 2026-11-20 every cycle crashed Isaac Sim while a
page was connected; the planner now runs in a process of its own (`docs/web-stream-cumotion-crash.md`).
While a cycle waits for a plan, the simulation pauses and Kit goes on drawing frames, about 10 a
second, so the page keeps its stream (before, the plans at a cycle's start held Kit up for 5 to 6 s,
and the page could lose the stream).

`--dev` turns on Isaac Sim's Python server (`isaacsim.code_editor.python_server`, the one Isaac
Sim's agent skills talk to), so that the running cell can be looked into from outside, without
starting Isaac Sim again for each question:

```powershell
python pick_place\remote_python.py -c "omni.usd.get_context().get_stage_url()"
python pick_place\remote_python.py probe.py        # a file of code
```

What is sent runs in Kit's Python, between the cell's steps, and can do anything the cell's own code
can. Looking is harmless; changing the stage while a cycle runs changes the cycle, and its result
then says nothing about the cell. The server listens on 127.0.0.1 only and runs only code that
carries the token `cell_app.py` makes at each start; the log says when it listens. The token is
left, with the port, in a file in the user's temp folder (`remote_python.connection_file`) for the
client, and the file is removed at exit. Kit also prints the token in its log. For two Isaac Sims
with `--dev`, give one another port: `--/exts/isaacsim.code_editor.python_server/port=8227`, and
`--port 8227` for the client.

Tested on 2026-11-23 with `--web --dev`, *Run 1 cycle* scripted on the toy block:
- The server listened once Kit had started, before the cell was built. Mid-cycle, the client read
  the stage's prims and the timeline, in about 0.2 s an answer.
- A name defined in one request was there in the next. A top-level `await` of Kit's next update
  worked, and an error came back as its traceback.
- A wrong token and no token were both refused, and the code did not run. The server listened
  on 127.0.0.1:8226 only.
- `post_quit()`, sent through the client, closed Isaac Sim cleanly, and the file was gone.
- Started again with the port already taken, the server could not listen: the log said so and why,
  and no file was left. The same cycle then came out identical, in every stored column but
  wall-clock times, to the first run's, which had been looked into mid-cycle.

Use the panel, not Isaac Sim's own controls, to run things. The toolbar's Play and Stop, and
selecting and dragging prims in the viewport, change the simulation under the cycle:
- A Stop or Pause during a cycle abandons the cycle, with a message saying so. While the cycle
  waits for a plan, the simulation is paused by the cycle itself (the toolbar shows it): a Stop then
  abandons the cycle too, and a Pause is undone when the plan comes.
- A moved wrist camera spoils every estimate after it, by a constant offset: its images stop
  matching the hand-eye calibration. That is the likely cause of a session on 2026-11-11 whose
  estimates went 12, then a steady 40 mm off, whatever the object. A scripted replay of the same
  sequence, untouched, stayed within 2.3 mm; the camera's moving is inferred from the steady offset,
  not seen in the log. Before each cycle the
  panel now puts the camera back on its mount if it was moved, and says so. A moved robot base
  stops the run.

While idle, the window shows the next cycle's start: the object at its start pose and the arm at
home. The stage itself holds the arm at zero joint angles, lying flat over the table; the arm goes
to home only once the simulation runs. So the window runs two physics steps and pauses. A cycle
always starts from a stopped simulation, as in the batch runs. With ROS 2, the status bar may show
*"ROS2 TF aggregation contributor '/ROS2Bridge/TF' did not submit transforms"* while paused. That is
the bridge noticing the pause, and it does no harm.

Tested on 2026-11-11, scripted:
- The camera: the mug, then the figurine, which had never been run through cycles. Both were
  placed, 2.5 and 1.6 mm from the target, and their poses were found 0.2 and 0.5 mm off.
- ROS 2: the mug, the lemon, the figurine. The locator switched objects with them, read the
  figurine's model that the window had just written, and both cycles were placed.

Tested on 2026-11-14, scripted, with the camera: the 2F-140 on the mug (start pose 0), then the RG2 on
the toy block, the Franka Hand on the jar, and back to the 2F-140 on the mug at start pose 0. The two
2F-140 cycles came out identical in every stored column but wall-clock times. The first start settled
the 56 gripper x object pairs not yet in `results/cell_rest_mounts.json` in about a minute.

The same script, run three more times on 2026-11-18, showed that windowed runs do not always repeat
exactly. One run matched 2026-11-14 in every column. In another, the Franka cycle came out slightly
different (same grasp, same outcome; motion 7.27 s against 7.23 s, finger closure 0.772 against
0.767). In the third, with the code as committed before, the Franka cycle and the final 2F-140 cycle
differed (placed 2.5 mm from the target, not 1.8 mm). The found poses were identical every time, so
the variation is in the motion and physics, not the camera; where it comes from is not known yet.

The panel's rules live in `cell_control.py`, which imports nothing of Kit: what can be chosen when,
running and stopping, and the lines the panel shows. The panel only draws the controller's state and
events, and its widgets call the controller's actions; `KitCell` in `cell_app.py` does the work in
the stage. Its tests use a fake cell and need no Isaac Sim:

```powershell
python -m unittest discover -s pick_place/tests     # any Python 3.10+, standard library only
C:\issacsim-6-2\python.bat -m unittest discover -s pick_place/tests   # also the planner's (need numpy)
```

The planner's tests (`tests/test_planner_process.py`) run Kit's side and the planning process with a
fake planner instead of cuMotion. They need numpy, so a plain Python skips them; Isaac Sim's
`python.bat` has it, and runs them without starting Kit.

`tests/test_web_contract.py` also records one session of the bridge's messages for the web page's
tests (`web/src/cell/contract.json`), and fails when they change: run it with `--write`, then the
page's tests.

Moving the rules there (2026-11-18) left the window's results as they were: the script above came out
identical to 2026-11-14 in every column on one of two runs, and the other differed only in the Franka
cycle, as the code before the move also did.

The refactoring into `cell_session.py` left `run_cell.py`'s results unchanged: the toy block (3
cycles, pose from the simulation) and the mug (2 cycles, camera) came out identical before and after,
in every stored column except wall-clock times.

Runs with the window open do not always repeat the headless batch runs. On the mug's start pose 0
with the camera, the headless batch chooses grasp 180, and windowed runs (`run_cell.py` without
`--headless`, and `cell_app.py`) choose grasp 116. The found pose agrees to 0.01 mm. The grasp choice
is that sensitive: in step 5 too, the ROS 2 runs chose differently on 3 of 50 cycles (see Step 5).
The measured results are the headless batches'.

## The cell

- **Robot**: Isaac Sim's UR10 asset (downloaded from NVIDIA's asset server to
  `assets/universal_robots/ur10`), because cuMotion ships a matching UR10 robot description. Its base
  sits at the world origin on the tabletop (z = 0, the same height as the matrix's table).
- **Gripper**: the same SimReady asset and calibration as in the matrix. `cell.py` removes its
  articulation root and its joint to the world and fixes its base to the UR10's `wrist_3_link`, so it
  becomes part of the arm's articulation. That link's frame is cuMotion's `tool0`, which every cycle
  checks (to 2 mm and 0.5°). The gripper's frame sits on it, so a stored grasp pose is directly the
  pose to send the tool to.
- **Object**: starts at the pose it settled to in the matrix (recomputed with the matrix's own
  code), turned about the vertical by up to 90° and shifted by up to 3 cm, seeded per cycle. The
  stored grasps are moved with it.
- **Pick spot** (0.75, −0.35) and **place spot** (0.75, 0.35), 0.7 m apart, in front of the robot.
  The place spot is the green one, the default (the benchmark's and the demonstrations'). `--place`
  names another, blue (0.50, 0.55) or red (0.95, 0.05), or any point on the table 8 cm or more inside
  its edge and 0.3 m or more from the arm's base (`cell_layout.py`). The cell has one place marker,
  moved there in the spot's colour (white for a free point), so on the green spot the scene and every
  cycle are as before: 10 mug cycles matched an earlier run's in every column, down to the grasp and
  the cycle time (run 136 against run 95). With the mug, 5/5 were placed on blue, 5/5 on red, 5/5 at
  (0.6, 0.0) and 2/2 on blue with the camera, within 1.2 mm (2026-12-01, runs 137-140). Each cycle
  stores its target (`place_x`, `place_y`); the instruction recorded with an episode stays "put it on
  the place marker", and its meta has the target as `place_xy`.
- **Physics**: PhysX on the CPU at 60 steps a second, the matrix's step (see 4 below on the solver).

## A cycle

| Phase | Motion | Gate (failing ends the cycle) |
|---|---|---|
| Choose a grasp | The planner gets the pre-grasp pose (10 cm back along the approach axis) of every robust grasp at once, as a goalset, and picks the one it reaches best. Every straight move below is then planned from there, before the arm moves; if one cannot be, that grasp is ruled out and the planner picks again | `unreachable` if no grasp is left (or 10 were ruled out) |
| To pre-grasp | Collision-free, with the table and the object as boxes | |
| Approach | Straight in along the approach axis, orientation fixed | Tool within 3 mm and 1° of the grasp |
| Close | Fingers to the close target, 1 s (as in the matrix) | `missed` if they close to where the pads meet |
| Lift | Straight up 15 cm | `dropped_lift` if the object rose less than half that |
| Transport | Straight line to 15 cm above the place pose | `dropped_transport` if the object moved 2 cm in the hand |
| Lower | Straight down, aimed so the object (not the tool) ends 3 mm above its rest pose, which absorbs any slip; but never lower than the nominal place pose | Tool within 1 cm |
| Release, retract, home | Open; back out 10 cm along the approach axis; home | |
| Result | After 1 s | `placed` if within 2 cm of the target pose and tilted under 10°, else `misplaced` |

Every motion also stops as `tracking` if the tool falls 2 cm behind the planned path. The moves
executed are the ones planned before the arm moved. Only the lower and the retract are planned again
during the cycle, for the slip, and they fall back to the pre-planned move if that fails.
The place pose is the grasp moved by the same shift as the object, so the gripper keeps its grasp
orientation and the object lands in the pose it was picked in.

The planner checks the arm and the gripper (spheres around each gripper body) against the table
and, on the way to the pre-grasp pose, the object. During approach, lift, lower and retract the
table is left out: those are short straight moves, and the matrix already checked that the
fingertip pads clear the table at the grasp. The carried object is not part of the planner's model;
the transport is a straight line at 15 cm.

The planner keeps to the arm's configuration at home (`--arm-window forward`, the default since
2026-11-30): the base within 90° of facing the table, the upper arm above horizontal, the elbow up,
the wrist down, and no joint over more than one turn (`cell.ARM_WINDOW`; the planning process
narrows the UR10's limits in its copy of the robot description). With the UR10's own ranges
(`--arm-window full`, as before) cuMotion was free to reach a grasp another way, and often did: in
the 300 planned cycles recorded for a policy (studies/demos.toml, run 3), 119 of the 247 placed turned
the base half round with the elbow down, and 45 more flipped the wrist. A planner does not mind,
but a policy learning joint targets from the cameras would be shown opposite motions for the same
view; and the half turn is slow. The mug on seed 3, the same ten start poses: 10/10 placed with the
window, 9/10 without (one unreachable), and the median placed cycle 9.5 s instead of 15.8 s (the
five that turned half round took about 16 s each).

The benchmark with the window (study run 4, 2026-11-30, `results/studies/benchmark-4.html`),
against its first run with the full ranges (run 1):

| Pose from | Placed, run 1 | Placed, run 4 | Median placed cycle |
|---|---|---|---|
| simulation | 43/50 | 44/50 | 8.7 to 10.5 s by object, from 10.0 to 16.7 s |
| camera | 47/50 | 47/50 | 10.8 to 12.5 s, from 13.1 to 16.4 s |

Changed, not better or worse (8 cycles worse, 9 better of 100, p = 1), and the cycle 30 to 45%
shorter. Every start pose the arm could not reach before now is (the mug's, the lemon's two, a beer
stein's). The one object that did worse is the beer stein from the simulation's pose, 4/10 from
7/10: with the window the planner chose its tilted grasps 38 and 28 eight times, and they slipped
33 to 38 mm in the hand on the way in five of them (38 had dropped two of three already in run 1);
the side grasp 33 it had chosen three times before was no longer chosen. With the camera the same
object did better, 9/10 from 7/10. The toy block's two camera failures are new: the tool fell 22
mm behind the lower's path in one cycle, and ended 6 mm off in the other.

Which robust grasp is taken is left to the planner too (`--grasp-order planner`, the default): it
takes whichever it reaches best, which the cameras cannot see. With the window, in the forward
demonstrations, wrist 3 at the grasp still jumped by more than 1.5 rad between objects turned to
nearly the same yaw, 2 to 16 times per object, each time to another grasp of the matrix (6 to 8 or
more used per object), and a SmolVLA trained on them turned wrist 3 too fast in the middle of its
chunks (see [Fine-tuning SmolVLA](#fine-tuning-smolvla)). `--grasp-order wrist` tries them one at a
time instead, the one wrist 3 turns least to from home first, grasps from the side (the approach
within about 17° of horizontal) last (`grasp_order.py`). The turn is predicted from the grasp's pose
without inverse kinematics: the tool's x axis' angle about its own axis, from the arm's sideways
axis, calibrated on the tool's pose at home. For the grasps the demonstrations used from above it
is within 0.02 rad of the recorded wrist 3 (median; 0.08 at the 90th percentile, 0.22 at most); the
planner's own choice was the least-turn one in 16% of them. Ranked so, offline over each object's
yaws from -90 to 90° (2° apart), the first choice keeps wrist 3 within 0.6 (the lemon) to 1.2 rad
(the toy block) of home and changes grasp at 4 to 13 fixed yaws, jumping 1.2 to 2.3 rad at most:
where the next grasp takes over, not at random. (Whether the planner reaches it is only known in
the cell; where it does not, the next is taken.) Recorded so (`studies/demos_wrist.toml`, 281/300
placed), wrist 3 at the grasp jumped by more than 1.5 rad 5 times over the five objects instead of
44, and a SmolVLA trained on them placed 35/50 against 22/50 (see
[Fine-tuning SmolVLA](#fine-tuning-smolvla)).

## What it took to make it work

Each of these failed a cycle, or the whole process, until fixed:

1. **Joint velocity targets.** Streaming only position targets made the drives' damping pull
   against the motion (the velocity target was zero). After about 0.25 s the UR10's `wrist_1` drive
   stopped holding, and the wrist fell back under gravity, 0.8 rad off its target. Velocity targets
   from the trajectory fixed it.
2. **Slower playback.** cuMotion times its trajectories at the URDF's joint limits. The simulated
   UR10's drives are force limited (56 N·m at the wrist) and lag at that pace, which takes the
   gripper off the planned, collision-free path. Motions are played at half speed (`--speed`).
3. **Solver iterations of the merged articulation.** The 2F-140 is simulated with 64 position
   iterations, the UR10 with 32. Merged at 32, a side grasp with the object wedged in the finger
   linkage spun `wrist_2` and `wrist_3` during the lift. The cell now gives the merged articulation
   the larger count.
4. **CPU physics.** Isaac Sim's default for this scene is PhysX's GPU dynamics and broadphase (with
   results read back to the CPU), which is also what the grasp matrix ran. With it, creating the
   second cuMotion optimizer of a cycle crashed Isaac Sim in 3 of 3 runs. Planning repeatedly with no
   physics never crashed, and with PhysX on the CPU no run has crashed in over 70 cycles. So the cell
   runs PhysX on the CPU. **The matrix and the cell therefore use different PhysX solvers**, which
   may account for part of any difference between their results. (2026-11-20: very likely CUDA work
   in Kit's process faulting cuMotion's managed memory, as the web page's stream later did;
   cuMotion now plans in a process of its own. See `docs/web-stream-cumotion-crash.md`. The
   physics stays on the CPU, so results stay comparable.)
5. **Plan the whole cycle before moving.** At first only the motion to the pre-grasp pose was planned
   up front, and each straight move was planned when its turn came. 8 of 30 cycles then failed with
   a move that could not be planned: the planner had picked a grasp whose approach, transport or
   lower was infeasible from there. Planning them all first, and ruling such grasps out, fixed that.
   Planning a move again from where the arm actually stopped sometimes failed even when the plan
   from the planned stop, a fraction of a millimetre away, had succeeded. So the pre-planned moves
   are the ones executed.
6. **Don't lower the fingers below the place pose.** The lower aims so the object, not the tool,
   lands on the table. A side grasp on the jar stopped 2 cm short of its lowered pose with the
   shoulder at its 330 N·m limit, pressing down. The likely cause: the jar had slid towards the palm,
   and the aim put the fingertips into the table, which they cleared by only a few millimetres at the
   grasp. The aim is now capped at the nominal place pose, and the same cycle placed the jar.
7. **Robot at the world origin.** The UR10's root joint has an empty `body0`, as the Franka Hand's
   did, which pinned that hand to the world origin in the matrix. The cell is built around the origin
   rather than moving the robot.

## Results (2026-11-09)

The 2F-140 on five objects, 10 cycles each, the object turned by up to 90° and shifted by up to 3 cm.
`results/pick_place_summary.md` has the full table and every failed cycle; `results/pick_place.sqlite`
the raw data. `results/renders/cell_mug/` has a picture of each phase of one cycle on the mug.

| Object | Robust grasps (matrix) | Placed | Failures | Side grasps chosen | Cycle s | Place error mm |
|---|---|---|---|---|---|---|
| Toy block | 31 | 9/10 | misplaced 1 | 2 | 10.0 | 0.4 |
| Mug | 28 | 9/10 | unreachable 1 | 0 | 16.1 | 0.4 |
| Jar | 45 | 10/10 | – | 6 | 16.3 | 1.2 |
| Beer stein | 34 | 7/10 | dropped in transport 2, unreachable 1 | 3 | 13.4 | 0.9 |
| Lemon | 49 | 8/10 | unreachable 2 | 6 | 16.3 | 0.2 |

**43 of 50 cycles placed (86%).** Cycle times and place errors are medians over placed cycles; the
cycle runs from the first planned motion to home, at half the planner's speed. Headless, a cycle took
about 30 s of wall time.

- **Placed objects land accurately**: median error 0.2 to 1.2 mm, and all but one within 5 mm; tilt
  at most 1.3°. Aiming the lower by the object rather than the tool absorbs the slip in the fingers
  (median 0 to 2.3 mm).
- **Unreachable (4 cycles)**: for those start poses the planner found no motion to the pre-grasp pose
  of any robust grasp. The mug has the fewest robust grasps (28). The planner's own failures can't
  be ruled out here, since it did fail spuriously on straight moves (see 5 above).
- **A robust grasp can still drop the object in transport.** Grasp 38 on the beer stein held under all
  three of the matrix's conditions, but each time the planner chose it, the stein slid 33 to 35 mm in
  the fingers during the carry. The matrix tests the hold against gravity alone; the arm also
  accelerates the object sideways.
- **Side grasps on the toy block let it turn in the fingers**, by 8° and 9° in two cycles. One fell
  over when released (tilted 89°); the other landed 18 mm off, the one placed cycle beyond 5 mm.
  The lower corrects the object's position for slip, not its orientation.
- **The planner uses few of the grasps**: 4 or 5 different ones per object over 10 cycles, chosen for
  reachability and motion, not for grasp quality. All of them are robust in the matrix.

## Step 4: the wrist camera (eye-in-hand)

In step 3 the simulation told the robot exactly where the object was. Here a depth camera on the
wrist looks at the pick area first, and the object's pose comes from that image alone. The grasps,
the planner's obstacle and the place target are all computed from the estimate; the true pose is
still read, but only to judge the gates and score the result.

```powershell
# once: hand-eye calibration (writes results/perception/handeye.json; another gripper: --gripper onrobot_rg2)
C:\issacsim-6-2\python.bat pick_place\handeye.py
# watch it
C:\issacsim-6-2\python.bat pick_place\run_cell.py --object mug_A07RDPW843 --perception camera
# several objects headless
.venv\Scripts\python.exe pick_place\run_batch.py --objects toy_block_6MPL7NVFVU,mug_A07RDPW843 --cycles 10 --perception camera
# the perception alone: save the camera's view of each start pose once, then measure offline
C:\issacsim-6-2\python.bat pick_place\capture_views.py --object mug_A07RDPW843
C:\issacsim-6-2\python.bat pick_place\perception_eval.py --noise perfect 1 2 --handeye results/perception/handeye.json --write
```

`--depth-noise` scales the depth noise (or `perfect`), `--handeye none` uses the mount as built
instead of the calibration. `--look-first --no-slip-correction` runs the step 3 controller (pose from
the simulation) under the camera mode's conditions, for comparisons. `--perception blind` is the
baseline without the camera: the robot takes the object to be at its nominal pose (at the pick spot,
not turned) and otherwise runs as in the camera mode (from the look pose, no slip correction).

### The camera

- **A RealSense D455, more or less.** Isaac Sim's D455 asset gives the optics (1.93 mm focal length on
  a 3.896 mm sensor: 90 x 64 degrees), at 640 x 400 pixels. The asset itself is not used: its body is
  a rigid body (it cannot sit inside the arm's articulation) and its render product has no resolution
  set (Replicator's default is 2048 x 1080).
- **On the gripper**, 2.5 cm outside the 2F-140's body on the side away from its fingers' travel and
  3 cm out from the flange, looking along the approach axis. The fingers show in the bottom corners of
  the image. The housing is a box of the D455's size, visual only; the planner knows it as spheres.
  The other grippers carry it by the same rule, each beside its own base (`camera_model.MOUNT_XYZ`):
  the Robotiq 2F-85 and Hand-E where the 2F-140 does (the same base), the Franka Hand 5.5 mm closer
  in (a narrower hand), the OnRobot RG2 and 2FG7 on their -y side, as they close along x. The RG2's
  and 2FG7's taller bodies fill the bottom third of the image; the object, in the middle of the image
  at the look pose, stays in view, and the perception leaves out everything more than 0.30 m above
  the table, the gripper included.
- **Depth** is the renderer's perfect depth with the effects of an active stereo camera added
  (`camera_model.simulate_depth`): disparity noise (about 1 mm at 0.45 m; an assumption, not a
  calibration), no depth where the second imager cannot see (beside near edges), on depth steps, or
  closer than the disparity search reaches. Isaac Sim has a stereo depth model of its own
  (`SingleViewDepthCameraSensor`), but it models passive stereo, which needs surface texture: on the
  plain table and objects it gave depth for 1 to 2% of the pixels. A D455 projects a dot pattern and
  measures such surfaces.
- **The look pose**: before choosing a grasp the arm puts the camera 0.22 m from the pick spot towards
  the robot's base, 0.45 m above the table, so it sees the object's top and the side facing the robot
  from about 28 degrees off vertical. One image is taken there.

### Hand-eye calibration

The camera's pose on the gripper is measured, not taken from the drawing (`handeye.py`). A ChArUco
board (5 x 4 squares of 50 mm, 38 mm markers) lies on the table; the arm shows it to the camera from
40 viewpoints 0.25 to 0.38 m away, tilted and rolled differently. At each, OpenCV finds the corners
and the board's pose in the camera (solvePnP, 0.06 to 0.26 px reprojection error), and the joints
give the gripper's pose. `cv2.calibrateHandEye` solves AX = XB with five methods; the one kept is the
one whose camera pose puts the board at the most consistent place in the world over the 40 views
(Park: 0.5 mm, 0.29 degrees spread), a check a real cell can make without ground truth.

Against the mount as built (which only the simulation knows) the calibration is 0.46 mm and 0.24
degrees off. The first attempt used 30 mm markers and views up to 0.45 m away: only 5 of 20 views
found enough corners (3 to 5 pixels per marker bit), and the result was 2.9 mm and 1.0 degree off.
One degree at 0.45 m is 8 mm on the object.

Each gripper carries the camera at its own place, so each has its own calibration, as a real cell
needs one after a tool change (`handeye.py --gripper <name>`, about a minute each; the 2F-140's is
`results/perception/handeye.json`, the others' `handeye_<gripper>.json`). Run on 2026-11-14, the same
40 viewpoints and the same selection by board spread:

| Gripper | Method kept | Views used | Board spread | Off the mount as built |
|---|---|---|---|---|
| 2F-140 | Park | 40 | 0.51 mm, 0.29° | 0.46 mm, 0.24° |
| 2F-85 | Park | 39 | 0.46 mm, 0.20° | 0.31 mm, 0.04° |
| Hand-E | Park | 39 | 0.48 mm, 0.23° | 0.29 mm, 0.07° |
| Franka Hand | Daniilidis | 39 | 0.43 mm, 0.20° | 0.11 mm, 0.05° |
| RG2 | Horaud | 39 | 0.52 mm, 0.24° | 0.45 mm, 0.07° |
| 2FG7 | Horaud | 38 | 0.51 mm, 0.24° | 0.87 mm, 0.17° |

Tsai, Park, Horaud and Daniilidis agree within 0.01 mm of board spread on every gripper, and within
0.2 mm of each other against the mount as built, so which one is kept matters little; Andreff is the
outlier each time (1.8 to 3.2 mm of spread, 4.9 to 8.9 mm off).

### Finding the object (`perception.py`)

1. Depth pixels become points in the world, with the camera's pose from the arm's joints and the
   calibrated mount, as a real robot would have it.
2. Points within 18 cm of the pick spot: the table plane is fitted (RANSAC) and removed, and the
   largest connected cluster above it is the object's visible surface (1300 to 3900 points).
3. The object's model, 3800 to 8800 points sampled from its visual mesh, is registered to it.
   4000 starting orientations spread over all rotations, each placed with its camera-facing side on
   the observed points and its lowest point on the table, are ranked coarsely; the best 300 get a
   short point-to-plane ICP and are scored, and the best 8 of those a full ICP. The score is the share
   of observed points the model explains, minus model points that the camera would have seen in
   front of what it saw (free space), minus model points sunk into the table.

No object is assumed symmetric. For the jar (about its axis) and the lemon the orientation about the
symmetry comes out arbitrary; the grasps then land on equivalent surface, and the place target is
computed from the object's centroid, which the estimate does get right (see 4 below). It takes 3.4
to 6.6 s of computing per image on this PC.

### What it took

1. **Plain Replicator annotators, not Isaac Sim's camera wrapper.** With `isaacsim.sensors`'
   `CameraSensor` attached to the camera, even if it was never read, creating the second cuMotion
   optimizer crashed Isaac Sim (3 of 3 runs), the same crash as with GPU physics in step 3. With
   `omni.replicator` annotators on the CPU it did not (6 of 6 plans, then every cycle since). The
   cause was very likely the one found on 2026-11-20 (`docs/web-stream-cumotion-crash.md`).
2. **A search that refines before it judges.** The first version fully refined only the 16 best of
   3000 coarse starts. Starts near the true pose ranked 100th to 450th on the coarse score, and the jar
   came out upside down in most noisy images while the true pose scored 1.0 against 0.6. The coarse
   rank now only preselects; the refined candidates' scores decide.
3. **A bigger calibration board**, as above.
4. **Place by the centroid, not the body origin.** The robot moves the object by what takes it, as
   seen, to the place spot. Computed with the body origin, a near-symmetric object's arbitrary
   orientation moved the origin: the lemon's origin is 37 mm below its centroid, an estimate turned 43
   degrees put it 27 mm off, and the lemon was put down 25 mm from the target. With the centroid the
   same cycle placed it 3.6 mm off.
5. **Plan the way home around the placed object.** The planner's object box stayed at the pick spot
   after the place. In one camera cycle a mug that had been released 2 mm from its target ended up
   109 mm away; rerun alone the same cycle placed it, so the cause is not proven. The way home is now
   planned around the object where the robot put it, and in the 50 camera cycles since, no placed
   object moved after release.

### Results (2026-11-10)

The 2F-140 on the same five objects and the same 10 start poses per object as step 3 (same seed),
under four conditions. *From the look pose*: the grasp choice starts at the camera's look pose, with
the camera's housing in the planner's model, as in the camera mode. *No correction*: the lower goes
to the place pose as planned, without the in-hand correction of step 3 (which needs the true pose).

| Object | Step 3: pose from the simulation | Step 4: pose from the camera | Simulation, from the look pose, no correction | Simulation, no correction |
|---|---|---|---|---|
| Toy block | 9/10 | 10/10 | 10/10 | 9/10 |
| Mug | 9/10 | 10/10 | 10/10 | 9/10 |
| Jar | 10/10 | 10/10 | 10/10 | 4/10 |
| Beer stein | 7/10 | 7/10 | 7/10 | 7/10 |
| Lemon | 8/10 | 10/10 | 10/10 | 8/10 |
| **All** | **43/50** | **47/50** | **47/50** | **37/50** |

- **The camera costs nothing here.** The camera mode and the third column differ only in where the
  pose comes from. Cycle by cycle, 46 cycles placed in both, one in each only and two in neither, all
  on the beer stein, whose failures are drops in transport (grasps 38 and 102) in every condition.
- **The pose estimates** (in the cycles, with the calibrated mount and the depth noise): centroid 0.5
  to 0.7 mm off (median per object; at most 1.3 mm), ADD-S 0.6 to 1.1 mm. The jar's orientation
  about its axis is arbitrary (median 99 degrees off), as is the lemon's once (43 degrees); both
  were placed 10 of 10.
- **Better than step 3, but not thanks to the camera.** Starting from the look pose, the planner
  chose top-down grasps (one side grasp in 50 cycles, against 17 in step 3) and found a motion every
  time: step 3's four `unreachable` cycles were the planner failing from home, not grasps out of reach.
- **Placing is less accurate without the in-hand correction**: median place errors of 1.4 to 8.1 mm
  per object with the camera and 1.6 to 8.2 mm with the simulation's pose under the same conditions,
  against 0.2 to 1.2 mm in step 3. Perception adds little to that.
- **Robust grasps that push.** Without the correction, the jar's side grasp 115 put the jar down 35
  to 45 mm off target in all 6 cycles that chose it, upright and without slipping. Measured along the
  cycle: the approach pushed the jar 8 to 22 mm, and after closing it sat 37 to 45 mm from where the
  grasp expected it. The matrix rates 115 robust and recorded 1.7 mm of movement while closing, but it
  starts its gripper at the grasp pose and never simulates the approach. Step 3 corrected the lower
  with the jar's true in-hand pose and so placed it within 1 mm, hiding the push. The camera mode did
  not choose grasp 115, so its 10/10 on the jar is luck, not a fix.

### Without the camera (2026-11-14)

Does the camera matter, or would the robot have placed the objects anyway? `--perception blind` runs
the same 50 start poses with the robot taking every object to be at its nominal pose, at the pick
spot and not turned; everything else is as in the camera mode.

| Object | Pose from the camera | Blind: nominal pose |
|---|---|---|
| Toy block | 10/10 | 4/10 |
| Mug | 10/10 | 3/10 |
| Jar | 10/10 | 6/10 |
| Beer stein | 7/10 | 4/10 |
| Lemon | 10/10 | 6/10 |
| **All** | **47/50** | **23/50** |

- **Blind works when the object happens to lie near where it is expected.** The start poses are
  shifted 6 to 35 mm from the pick spot and turned up to 90 degrees. Of the 20 cycles shifted 11 mm or
  less, blind placed 19; of the 30 shifted 22 mm or more, 4. A blind place is off by about the start
  shift (most misplaced cycles 26 to 34 mm, against a 20 mm tolerance), since the robot moves the
  object as if it had started at the pick spot.
- **The four exceptions are round objects**: the jar and the lemon, two cycles each, were moved
  towards the gripper's centre by the approach or the closing fingers, which took out most of the
  shift (placed 3 to 18 mm off).
- **Contacts it does not expect.** In three mug cycles the gripper ran into the mug on the way in (the
  approach is planned around the mug where it is assumed to be) and fell 22 to 70 mm behind its path.
  The beer stein was dropped in five cycles, all shifted 22 mm or more; in two it never rose.
- **Cycle by cycle against the camera**: 21 placed by both, 26 only with the camera, 2 only blind (the
  beer stein, whose marginal grasps drop in every condition), 1 by neither.
- **Blind chose the same grasp in nearly every cycle** (one per object, two for the toy block), since
  it always aims at the same pose.
- **The gap measures the test's spread, not the camera alone.** With objects fed to a fixed spot (a
  jig or a fixture) blind would do as well; with more spread it would do worse. The camera's value
  here is that the cell no longer needs the object where it is expected.

`results/pick_place_summary.md` has every condition, the cycle-by-cycle comparisons and every
failed cycle; `results/perception_summary.md` the perception alone on the 50 saved views at other
noise levels.

### Other grippers: first trials (2026-11-14)

The batches above are all the 2F-140's. The other five grippers were first run through a few cycles
each, to check that the cell works with them, on an object with robust grasps for each (start poses
0 to 4; scratch databases, not in `results/`):

| Gripper | Object | Robust grasps | Pose from the simulation (3 cycles) | Camera (5 cycles) | Camera's pose error |
|---|---|---|---|---|---|
| 2F-85 | toy block | 69 | 2 placed, 1 tracking | 4 placed, 1 dropped | 0.3 to 1.0 mm |
| Franka Hand | jar | 16 | 2 placed, 1 tracking | 3 placed, 2 dropped | 0.4 to 0.7 mm |
| Hand-E | beer stein | 25 | 2 dropped, 1 misplaced | 2 placed, 2 tracking, 1 misplaced | 0.2 to 0.5 mm |
| RG2 | toy block | 67 | (did not mount, since fixed) | 1 placed, 2 tracking, 1 dropped, 1 misplaced | 0.4 to 1.4 mm |
| 2FG7 | jar | 27 | 2 tracking, 1 dropped | 3 tracking, 2 dropped | 0.8 to 1.1 mm |

The camera found the object to about a millimetre with every gripper (centre error; the jar is turned
about its axis by up to 144 degrees in the estimate, which its symmetry hides: ADD-S 1.0 to 1.2 mm).
What fails is the grasp, and mostly the approach: the arm stops short of the grasp pose (`tracking`,
3 to 24 mm off) because the fingers meet the object or the table on the way in, or the approach
pushes the object (12 to 18 mm, the Hand-E's stein) before the fingers close. That is the limit noted
under step 4, that the grasp matrix starts its gripper at the grasp pose and never simulates the
approach. It bites harder on these grippers than on the 2F-140, why exactly is not looked into yet;
the two that open least (Hand-E 50 mm, 2FG7 38 mm of stroke) are among the worst. So the matrix's
robust rate does not rank the grippers for this cell: the RG2, second in the matrix (33% robust),
placed 1 of 5. These are a handful of cycles each, enough to see the cell works and where it fails,
not to rank the grippers.

The RG2 at first did not mount at all: its asset ties its base to the gripper's root Xform, not to
an empty target, and `cell.mount_gripper()` looked only for the latter. It now treats a joint to a
prim without a rigid body as a joint to the world too (it finds the same joint as before on the
other five).

## Step 5: ROS 2

`run_cell.py --perception ros` makes the cell a ROS 2 system. Isaac Sim plays the robot: through its
ROS 2 bridge it publishes `/clock`, `/joint_states` and the arm's TF tree every physics step, and the
wrist camera's depth, colour and intrinsics when the cycle looks (`ros_link.py`). The
`object_locator` node (`ros2_ws/src/pick_place_ros`, on ROS 2 Jazzy for Windows) gets the camera's
pose from TF, the arm's links from Isaac Sim and the camera mount from the hand-eye calibration
published as a static transform. It runs the step 4 perception unchanged and answers on
`/object_pose`. The cycle waits for that answer and goes on as in step 4. RViz2 shows the TF tree, the
camera image, the points taken as the object and the model at its estimated pose. How to run it, the
topics and the setup are in `ros2_ws/README.md`.

| Object | Camera, in Isaac Sim's process (step 4) | Camera via ROS 2 (step 5) |
|---|---|---|
| Toy block | 10/10 | 10/10 |
| Mug | 10/10 | 10/10 |
| Jar | 10/10 | 10/10 |
| Beer stein | 7/10 | 7/10 |
| Lemon | 10/10 | 10/10 |
| **All** | **47/50** | **47/50** |

The same estimates (centroid 0.57 mm off at the median, 1.28 mm at most), the same success. 43 of the
50 cycles had the same outcome with the same grasp. The beer stein's grasps 38 and 102 dropped or
held in four cycles either way: they are that marginal. In three cycles a different grasp was
chosen, after an estimate that differed in the last digits (the ROS 2 environment has numpy 1.26 and
scipy 1.14, Isaac Sim numpy 2.3 and scipy 1.17); those were placed either way. The answer took 4.3 s
of wall time at the median against 4.0 s in-process: about 0.3 s for the images over DDS and the
extra point clouds for RViz2. The simulation waits for it, as it does for the in-process perception.

What it took is in `ros2_ws/README.md`: Fast DDS instead of Isaac Sim's default Zenoh, the TF
publisher pointed at the articulation root, a TF buffer that survives the clock restarting every
cycle, and stopping the node's Python process as well as its Windows launcher. No WSL: ROS 2 Jazzy
for Windows and Isaac Sim's bundled Jazzy talk on the same PC.

## Not done yet

- **MoveIt 2** (the next step): plan the motions in ROS 2 instead of with cuMotion inside Isaac Sim,
  driving the UR10 through ros2_control. MoveIt 2 has no Windows build, so it needs Linux (WSL with
  mirrored networking, or Docker).
- The planner does not model the carried object, and the place spot is open table, not a bin.
- The grasp matrix never simulates the approach (it starts its gripper at the grasp pose), so a
  robust grasp can still push the object on the way in (the jar's side grasp 115, above). It could
  start from the pre-grasp pose and move in, and store the object's in-hand pose after closing.
- The robot does not know where the object sits in its hand after closing. Step 3 corrected the
  lower with the true in-hand pose; with the camera there is nothing to correct it with.
- The camera's view is easier than a real one: the model is the very mesh that is rendered, the
  intrinsics and the arm's kinematics are exact, the images are clean, and there is one object on a
  plain table. The depth noise model is an assumption. Learned pose estimators that handle clutter
  and model mismatch (FoundationPose, in Isaac ROS) fit step 5.
- Batches with one gripper only. The other five run (`--gripper`, or the window's gripper list), with
  their own camera mounts and hand-eye calibrations, but have had only a few trial cycles each, and
  their approaches fail far more often than the 2F-140's.
