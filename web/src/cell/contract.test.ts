/**
 * The page against what Kit's bridge really sends: contract.json is one session recorded from
 * pick_place/web_bridge.py and the real controller, with a fake cell (pick_place/tests/test_web_contract.py,
 * which also fails when the bridge's messages change). It is played through the page's link, as the
 * stream would hand it over, and every state, event and answer is checked against protocol.ts.
 */
import { describe, expect, it } from 'vitest';
import { KitLink } from '../kit/link';
import { PROTOCOL } from '../kit/protocol';
import type {
    Action, Answer, CameraChoice, CellEvent, CellState, Choice, ConfirmedEvent, ConversationState, DismissedEvent, GripperChoice,
    HeadingEvent, MoveState, PlaceChoice, PlaceState, PlanState, PolicyProgress, PolicyTrace, ReplyEvent, ResultEvent, SaidEvent,
    SceneState, TargetsEvent, ViewState, WarningEvent,
} from '../kit/protocol';
import type { OutgoingMessage, StreamCallbacks, StreamOptions, Streamer } from '../kit/streamer';
import contract from './contract.json';
import { chatLines } from './chat';
import { EMPTY, isLog, look, reduce } from './results';

type Step = { send: { action: Action; request_id: string } & Record<string, unknown> } | { receive: { event_type: string; payload: unknown } };
const steps = contract as unknown as Step[];

// What each field holds. `satisfies` ties these to protocol.ts: a field missing here, or one protocol.ts does not
// have, fails the type-check (npm run build).
type Kind =
    'string' | 'number' | 'boolean' | 'array' | 'object' | 'number|null' | 'string|null' | 'object|null' | 'boolean|null' | 'array|null';

const STATE = {
    perception: 'string', info: 'string', gripper: 'string', object: 'string', pose: 'number', busy: 'boolean',
    by: 'string|null', held: 'string|null',
    stopping: 'boolean', fixed_gripper: 'boolean', status: 'string', grippers: 'array', objects: 'array', place: 'object',
    places: 'array', view: 'object', conversation: 'object|null', object_at: 'object|null', lies_why: 'string|null',
    policy: 'object|null',
} satisfies Record<keyof CellState, Kind>;
const PROGRESS = {
    policy: 'string', instruction: 'string', requests: 'number', last_ms: 'number|null', mean_ms: 'number|null',
    actions: 'number|null', gripper: 'string', tool: 'array', elapsed_s: 'number', max_s: 'number',
} satisfies Record<keyof PolicyProgress, Kind>;
const TRACE = {
    policy: 'string', instruction: 'string', ask_every_s: 'number', max_s: 'number', requests: 'array', gripper: 'array',
    end: 'string|null', cycle_s: 'number|null',
} satisfies Record<keyof PolicyTrace, Kind>;
const TRACE_REQUEST = { t: 'number', ms: 'number', actions: 'number' } satisfies Record<keyof PolicyTrace['requests'][number], Kind>;
const TRACE_GRIPPER = { t: 'number', to: 'string' } satisfies Record<keyof PolicyTrace['gripper'][number], Kind>;
const CONVERSATION = { waiting: 'boolean', proposal: 'object|null', scene: 'object' } satisfies Record<keyof ConversationState, Kind>;
const SCENE = {
    objects: 'array', spots: 'array', table: 'object', frame: 'string', current: 'object',
} satisfies Record<keyof SceneState, Kind>;
const SCENE_OBJECT = { name: 'string', kind: 'string' } satisfies Record<keyof SceneState['objects'][number], Kind>;
const SCENE_CURRENT = {
    gripper: 'string', object: 'string', place: 'string', object_at: 'string', can_take_where_it_lies: 'boolean',
    why_not_where_it_lies: 'string|null',
} satisfies Record<keyof SceneState['current'], Kind>;
const MOVE = {
    object: 'string', kind: 'string', place: 'object', where: 'string', from: 'string', text: 'string',
} satisfies Record<keyof MoveState, Kind>;
const PLAN = { moves: 'array', text: 'string' } satisfies Record<keyof PlanState, Kind>;
const MOVE_PLACE = { spot: 'string|null', xy: 'array' } satisfies Record<keyof MoveState['place'], Kind>;
const PLACE = { spot: 'string|null', xy: 'array', text: 'string' } satisfies Record<keyof PlaceState, Kind>;
const PLACES = { name: 'string', text: 'string', xy: 'array', colour: 'array', added: 'boolean' } satisfies Record<keyof PlaceChoice, Kind>;
const VIEW = { camera: 'string|null', cameras: 'array', unit: 'string|null', grid: 'boolean|null' } satisfies Record<keyof ViewState, Kind>;
const CAMERA = { path: 'string', name: 'string' } satisfies Record<keyof CameraChoice, Kind>;
const GRIPPER = { name: 'string', text: 'string', usable: 'boolean' } satisfies Record<keyof GripperChoice, Kind>;
const CHOICE = { name: 'string', text: 'string' } satisfies Record<keyof Choice, Kind>;
const HEADING = { type: 'string', gripper: 'string', object: 'string', text: 'string', at: 'number' } satisfies Record<keyof HeadingEvent, Kind>;
const RESULT = {
    type: 'string', pose: 'number', ok: 'boolean', text: 'string', outcome: 'string', place_error_m: 'number|null',
    tilt_deg: 'number|null', est_centre_mm: 'number|null', est_rot_deg: 'number|null', grasp_index: 'number|null',
    detail: 'string|null', cycle_s: 'number|null', policy: 'object|null', at: 'number',
} satisfies Record<keyof ResultEvent, Kind>;
const WARNING = { type: 'string', text: 'string', at: 'number' } satisfies Record<keyof WarningEvent, Kind>;
const SAID = { type: 'string', text: 'string', said: 'string', at: 'number' } satisfies Record<keyof SaidEvent, Kind>;
const TARGETS = { type: 'string', text: 'string', targets: 'array', at: 'number' } satisfies Record<keyof TargetsEvent, Kind>;
const TARGET = { name: 'string', xy: 'array', colour: 'array' } satisfies Record<keyof TargetsEvent['targets'][number], Kind>;
const CONFIRMED = { type: 'string', text: 'string', moves: 'array', at: 'number' } satisfies Record<keyof ConfirmedEvent, Kind>;
const DISMISSED = { type: 'string', text: 'string', moves: 'array', at: 'number' } satisfies Record<keyof DismissedEvent, Kind>;
const REPLY = {
    type: 'string', text: 'string', reply: 'string', moves: 'array|null', problem: 'string|null', details: 'object|null', at: 'number',
} satisfies Record<keyof ReplyEvent, Kind>;
const ANSWER = {
    request_id: 'string', ok: 'boolean', error: 'string', state: 'object', protocol: 'number', log: 'array', point: 'array',
} satisfies Record<keyof Answer, Kind>;
const EVENTS: Record<CellEvent['type'], Record<string, Kind>> = {
    heading: HEADING, result: RESULT, warning: WARNING, targets: TARGETS, said: SAID, reply: REPLY, confirmed: CONFIRMED,
    dismissed: DISMISSED,
};

function sceneProblems(scene: SceneState): string[] {
    return [...problems(scene, SCENE), ...scene.objects.flatMap((o) => problems(o, SCENE_OBJECT)), ...problems(scene.current, SCENE_CURRENT)];
}

function moveProblems(moves: MoveState[] | null): string[] {
    return (moves ?? []).flatMap((move) => [...problems(move, MOVE), ...problems(move.place, MOVE_PLACE)]);
}

function planProblems(plan: PlanState | null): string[] {
    return plan === null ? [] : [...problems(plan, PLAN), ...moveProblems(plan.moves)];
}

function kindOf(value: unknown): string {
    if (value === null) return 'null';
    if (Array.isArray(value)) return 'array';
    return typeof value;
}

/** Whether `value` has the fields of `fields` (all of them, unless `optional`), each of its kind, and no others. */
function problems(value: unknown, fields: Record<string, Kind>, optional = false): string[] {
    if (kindOf(value) !== 'object') return [`not an object: ${JSON.stringify(value)}`];
    const object = value as Record<string, unknown>;
    const found = [];
    for (const key of Object.keys(object)) {
        if (!(key in fields)) found.push(`unknown field ${key}`);
        else if (!fields[key].split('|').includes(kindOf(object[key]))) found.push(`${key} is ${kindOf(object[key])}, not ${fields[key]}`);
    }
    if (!optional) for (const key of Object.keys(fields)) if (!(key in object)) found.push(`missing ${key}`);
    return found;
}

function stateProblems(state: CellState): string[] {
    return [
        ...problems(state, STATE),
        ...state.grippers.flatMap((g) => problems(g, GRIPPER)),
        ...state.objects.flatMap((o) => problems(o, CHOICE)),
        ...problems(state.place, PLACE),
        ...state.places.flatMap((p) => problems(p, PLACES)),
        ...[state.place, ...state.places].flatMap((p) => (p.xy.length === 2 && p.xy.every((v) => typeof v === 'number')
            ? [] : [`xy is not [x, y]: ${JSON.stringify(p.xy)}`])),
        ...problems(state.view, VIEW),
        ...state.view.cameras.flatMap((c) => problems(c, CAMERA)),
        ...(state.policy === null ? [] : problems(state.policy, PROGRESS)),
        ...(state.conversation === null ? [] : [
            ...problems(state.conversation, CONVERSATION), ...planProblems(state.conversation.proposal),
            ...sceneProblems(state.conversation.scene),
        ]),
    ];
}

const OPTIONS: StreamOptions = { server: '127.0.0.1', port: 49100, videoElementId: 'v', audioElementId: 'a', width: 1920, height: 1080 };

class Recorder implements Streamer {
    sent: OutgoingMessage[] = [];
    callbacks!: StreamCallbacks;

    start(_options: StreamOptions, callbacks: StreamCallbacks): void {
        this.callbacks = callbacks;
    }

    send(message: OutgoingMessage): Promise<unknown> {
        this.sent.push(message);
        return Promise.resolve();
    }
}

/** The session through the page's link: what it sent, and the events, states and answers it passed on. */
function replay() {
    const streamer = new Recorder();
    const ids = steps.flatMap((step) => ('send' in step ? [step.send.request_id] : []));
    let n = 0;
    const link = new KitLink(streamer, 1000, () => ids[n++]);
    const events: CellEvent[] = [];
    const states: CellState[] = [];
    link.listener = { event: (e) => events.push(e), state: (s) => states.push(s), status() {} };
    link.connect(OPTIONS);
    streamer.callbacks.started();
    const answers: Promise<Answer>[] = [];
    for (const step of steps) {
        if ('send' in step) {
            const { action, request_id: _id, ...args } = step.send;
            answers.push(link.request(action, args));
        } else {
            // The messaging extension puts its own id on each message; the page does not use it.
            link.receive({ ...step.receive, id: 'kit' });
        }
    }
    return { streamer, events, states, answers: Promise.all(answers) };
}

describe('the page against what the bridge sends (contract.json)', () => {
    it('sends each request as the bridge reads it', () => {
        const { streamer } = replay();
        const sent = steps.flatMap((step) => ('send' in step ? [step.send] : []));
        expect(streamer.sent.map((m) => m.event_type)).toEqual(sent.map(() => 'cell:request'));
        expect(streamer.sent.map((m) => m.payload)).toEqual(sent);
    });

    it('gets the answer to each request, by its request_id, each an Answer', async () => {
        const answers = await replay().answers;
        const asked = steps.flatMap((step) => ('send' in step ? [step.send] : []));
        expect(answers.map((a) => a.request_id)).toEqual(asked.map((s) => s.request_id));
        for (const answer of answers) {
            expect(problems(answer, ANSWER, true)).toEqual([]);
            expect(typeof answer.ok).toBe('boolean');
            expect(stateProblems(answer.state!)).toEqual([]);
            if (answer.ok === false) expect(answer.error).toBeTruthy();
        }
        const hellos = answers.filter((_answer, i) => asked[i].action === 'hello');
        expect(hellos.map((a) => a.protocol)).toEqual([PROTOCOL, PROTOCOL]);
        expect(answers.filter((a) => !a.ok).map((a) => a.error)).toEqual([
            'busy: wait until the cycles run, or the cell being built, are done',
            'busy: wait until the cycles run, or the cell being built, are done',
            '(0.750, -0.350) is within 0.2 m of the pick spot, where the object starts',
            'Claude is reading what was said: wait for its reply',
            'the stage has no camera /World/nothing',
            '(1.300, 0.000) is off the table or within 8 cm of its edge (x -0.27 to 1.17, y -0.72 to 0.72)',
            '(1.500, 0.000) is off the table or within 8 cm of its edge (x -0.27 to 1.17, y -0.72 to 0.72)',
            'nothing to dismiss',
            "unknown action: 'fly'",
        ]);
        const switched = answers.find((_answer, i) => asked[i].action === 'camera' && answers[i].ok)!;
        expect(switched.state!.busy).toBe(true);
        expect(switched.state!.view.camera).toBe(asked[answers.indexOf(switched)].path);
    });

    it('passes on states that are CellStates', () => {
        const { states } = replay();
        expect(states.length).toBeGreaterThan(10);
        for (const state of states) expect(stateProblems(state)).toEqual([]);
        expect(states.some((s) => s.busy) && states.some((s) => s.stopping)).toBe(true);
        expect(states.at(-1)).toMatchObject({ gripper: 'onrobot_rg2', object: 'valve', pose: 11, busy: false, stopping: false });
        expect(states.at(-1)!.place).toEqual({ spot: 't2', xy: [0.4, 0.4], text: 'the t2 spot' });
        // Moved on from the red spot to t2, where the confirmed move left it: shown there, to go on from.
        expect(states.at(-1)!.object_at).toEqual(
            { where: 'where it lies', xy: [0.4, 0.4], text: 'where the last move left it, on the t2 spot, at (0.400, 0.400)' });
        expect(states.at(-1)!.lies_why).toBeNull();
        expect(states.some((s) => s.conversation?.waiting)).toBe(true);
        // While Claude reads, the controls are held; the confirmed move runs for the conversation; a run, for the controls.
        expect(states.find((s) => s.conversation?.waiting)!.held).toBe('Claude is reading what was said: wait for its reply');
        expect(new Set(states.filter((s) => s.busy).map((s) => s.by))).toEqual(new Set(['controls', 'conversation']));
        expect(states.filter((s) => !s.busy).every((s) => s.by === null)).toBe(true);
        expect(states.find((s) => s.conversation?.proposal)!.conversation!.proposal).toEqual({
            moves: [{
                object: 'valve', kind: 'valve', place: { spot: 'red', xy: [0.95, 0.05] }, where: 'the red spot', from: 'start',
                text: 'valve to the red spot',
            }],
            text: 'valve to the red spot',
        });
        expect([...states].reverse().find((s) => s.conversation?.proposal)!.conversation!.proposal!.text)
            .toBe('toy to the blue spot, then valve to the t2 spot');
        expect(states.at(-1)!.conversation!.scene.current).toEqual({
            gripper: 'RG2', object: 'valve', place: 'the t2 spot', object_at: 'where the last move left it, on the t2 spot, at (0.400, 0.400)',
            can_take_where_it_lies: true, why_not_where_it_lies: null,
        });
        expect(states.at(-1)!.conversation).toMatchObject({ waiting: false, proposal: null });
        expect([states[0].view.grid, states.at(-1)!.view.grid]).toEqual([false, true]); // off at first; turned on
        expect(states.at(-1)!.places.map((p) => [p.name, p.added])).toEqual(
            [['green', false], ['blue', false], ['red', false], ['t1', true], ['t2', true]]);
        expect(states.at(-1)!.places[3].colour).toEqual([0.949, 0.7569, 0.1804]);
    });

    it('passes on events that are CellEvents', () => {
        const { events } = replay();
        for (const event of events) expect(problems(event, EVENTS[event.type])).toEqual([]);
        const traces = events.flatMap((e) => (e.type === 'result' && e.policy ? [e.policy] : []));
        expect(traces).toHaveLength(1); // the policy's move; the planner's cycles say null
        for (const t of traces) {
            expect([...problems(t, TRACE), ...t.requests.flatMap((r) => problems(r, TRACE_REQUEST)),
                    ...t.gripper.flatMap((g) => problems(g, TRACE_GRIPPER))]).toEqual([]);
        }
        for (const event of events) {
            if ('moves' in event) expect(moveProblems(event.moves)).toEqual([]);
            if (event.type === 'targets') for (const t of event.targets) expect(problems(t, TARGET)).toEqual([]);
        }
        expect(events.map((e) => e.type)).toEqual(
            ['heading', 'warning', 'result', 'result', 'heading', 'heading', 'result', 'heading', 'heading', 'result', 'heading',
             'targets', 'heading', 'said', 'reply', 'confirmed', 'heading', 'result', 'said', 'reply', 'confirmed', 'heading', 'result',
             'said', 'reply', 'said', 'reply', 'dismissed']);
        expect(events.filter((e) => e.type === 'heading').map((e) => e.text)).toEqual(
            ['2F-140 x mug', '2F-140 x toy', '2F-140 x toy, to the blue spot', 'RG2 x toy, to the blue spot', 'RG2 x toy, to (0.600, 0.000)',
             'RG2 x toy, to (0.700, 0.300)', 'RG2 x toy, to the t1 spot', 'RG2 x valve, to the red spot', 'RG2 x valve, to the t2 spot']);
        expect(events.filter((e): e is ResultEvent => e.type === 'result').map((e) => e.est_centre_mm)).toEqual([0.6, 0.6, 0.6, null, null, null]);
        const replies = events.filter((e): e is ReplyEvent => e.type === 'reply');
        expect(replies.map((e) => [e.moves?.map((m) => m.text) ?? null, e.problem])).toEqual([
            [['valve to the red spot'], null],
            [['valve from where it lies to the t2 spot'], null],
            [null, 'the instruction service did not answer: [WinError 10061] the connection was refused'],
            [['toy to the blue spot', 'valve to the t2 spot'], null],
        ]);
    });

    it('draws the same results list from the events as they came and from hello\'s log', async () => {
        const { events, answers } = replay();
        const live = reduce(EMPTY, { type: 'add', events });
        const log = (await answers).at(-1)!.log!;
        const reloaded = reduce(EMPTY, { type: 'replace', events: log });
        expect(reloaded.rows.map((r) => r.event)).toEqual(live.rows.map((r) => r.event));
        expect(live.rows.filter((r) => isLog(r.event)).map((r) => look(r.event))).toEqual(
            ['heading', 'bad', 'good', 'bad', 'heading', 'heading', 'good', 'heading', 'heading', 'good', 'heading', 'heading', 'heading',
             'good', 'heading', 'good']);
        expect(chatLines(reloaded.rows).map(({ key: _key, ...line }) => line)).toEqual([
            { who: 'note', text: 'Targets added: t1, t2', tone: 'good' },
            { who: 'you', text: 'put the valve on the red marker' },
            { who: 'claude', text: "I'll put the valve on the red spot.", problem: null, details: expect.objectContaining({ seconds: 2.41 }) },
            { who: 'note', text: 'Confirmed: the valve to the red spot, in one cycle', tone: 'dim' },
            { who: 'note', text: 'placed, 4.2 mm from the target', tone: 'good', policy: expect.objectContaining({ end: 'done', cycle_s: 6.2 }) },
            { who: 'you', text: 'now move it on to t2' },
            { who: 'claude', text: "I'll move the valve on from the red spot to t2.", problem: null, details: null },
            { who: 'note', text: 'Confirmed: the valve from where it lies to the t2 spot, in one cycle', tone: 'dim' },
            { who: 'note', text: 'placed, 4.2 mm from the target', tone: 'good' },
            { who: 'you', text: 'and again' },
            { who: 'claude', text: '(no answer)', problem: 'the instruction service did not answer: [WinError 10061] the connection was refused',
              details: null },
            { who: 'you', text: 'the toy to blue, then the valve to t2' },
            { who: 'claude', text: 'The toy to the blue spot, then the valve to t2?', problem: null, details: null },
            { who: 'note', text: 'Dismissed: the toy to the blue spot, then the valve to the t2 spot', tone: 'dim' },
        ]);
        expect(live.rows.map((r) => r.event.text)).toContain('   1   dropped_lift, 4.2 mm from the target; found 0.6 mm / 0.8 deg off; grasp 116  (approach: tool 7.0 mm off)');
    });
});
