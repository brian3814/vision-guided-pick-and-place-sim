/**
 * What the page and Kit say to each other over the stream's data channel: the messages of
 * pick_place/web_bridge.py, whose docstring is the reference, carrying the state and events of
 * pick_place/cell_control.py.
 *
 *     page -> Kit    cell:request    {action, request_id, ...}            one per user action
 *     Kit -> page    cell:response   {ok, error, state, request_id, ...}  whether the action was taken
 *     Kit -> page    cell:event      {event}    each controller event but state: heading, result, warning
 *     Kit -> page    cell:state      {state}    the controller's state, whenever it changed
 *
 * The state also carries the viewport's cameras (`view`, pick_place/viewport_cameras.py), which the
 * camera action switches between, at any time, and the stage's unit of length. The place_at action
 * puts a point of the view on the table, through the camera the viewport looks through. With an
 * instruction service, the page talks to the cell (pick_place/conversation.py): what is said goes to
 * Claude, and a move it reads there is carried out once confirmed.
 */

// 2: the state carries the viewport's cameras (`view`), and the camera action; 3: `view` names the stage's unit;
// 4: the state carries where the object goes (`place`) and the spots (`places`), and the place action;
// 5: the place_at action, a point of the view put on the table; 6: the conversation (`conversation`, the say,
// confirm and dismiss actions, the said and reply events); 7: the state says for whom the cell is busy (`by`) and
// why the controls are held (`held`), and the controls and the conversation are refused while the other acts; the
// conversation's scene in the state, and the confirmed and dismissed events, for the page's chat; the table_point
// and add_targets actions, the targets event, and each spot's colour in the state; the grid action, and `view.grid`
export const PROTOCOL = 8;
export const REQUEST = 'cell:request';
export const RESPONSE = 'cell:response';
export const EVENT = 'cell:event';
export const STATE = 'cell:state';

/** The actions, and what each takes: hello, gripper {name}, object {name}, pose {pose}, place {spot}
 * or {x, y} (a point on the table, in metres), place_at {u, v} (a point of the view, from its left and
 * top, as shares of its width and height: the point of the table Kit's viewport shows there), run {n},
 * stop, camera {path}, grid {on}; table_point {u, v} (where a point of the view is on the table, and whether it can be a
 * spot: nothing changes), add_targets {targets: [{name, x, y, colour: '#rrggbb'}]} (spots of the operator's own,
 * all or none); with an instruction service, say {text, language}, confirm, dismiss. */
export type Action =
    | 'hello' | 'gripper' | 'object' | 'pose' | 'place' | 'place_at' | 'run' | 'stop' | 'camera' | 'grid'
    | 'table_point' | 'add_targets' | 'say' | 'confirm' | 'dismiss';

export interface Choice {
    name: string;
    /** As the list shows it: the label, how many objects or grasps, whether batch-tested. */
    text: string;
}

export interface GripperChoice extends Choice {
    /** False without a hand-eye calibration (with the camera): shown, not chosen. */
    usable: boolean;
}

export interface CameraChoice {
    /** The camera's prim path: what the camera action takes. */
    path: string;
    /** As Isaac Sim's camera menu names it: Perspective, Top, Front, Right, or the prim's name. */
    name: string;
}

/** Where the object is put down: on the table, x forward from the arm's base, y to its left, in metres. */
export interface PlaceState {
    /** The spot's name; null for a point given by x and y. */
    spot: string | null;
    xy: [number, number];
    /** As the panel says it: "the blue spot", or "(0.600, 0.000)" for a point. */
    text: string;
}

/** A named spot the object can be put down on: the cell's three, and those added while Kit runs. */
export interface PlaceChoice extends Choice {
    xy: [number, number];
    /** Its marker's colour: red, green and blue, each 0 to 1. */
    colour: [number, number, number];
    /** Added while Kit runs (add_targets), not one of the cell's three. */
    added: boolean;
}

/** A move read from what was said, for the operator to confirm: the object put down at the place, in one cycle. */
export interface MoveState {
    object: string;
    /** What the object is, from its name: "toy block". */
    kind: string;
    place: { spot: string | null; xy: [number, number] };
    /** The place in words: "the blue spot", "(0.950, 0.150)". */
    where: string;
    /** Where the cycle takes the object: its start spot, or where the move before left it. */
    from: 'start' | 'where_it_lies';
    /** "toy_block_6MPL7NVFVU to the blue spot" */
    text: string;
}

/** Moves to confirm, in order, one cycle each (each starts the object at its start spot). */
export interface PlanState {
    moves: MoveState[];
    /** "toy to the blue spot, then mug to (0.500, 0.650)" */
    text: string;
}

/** What Claude is told of the cell with each sentence (Conversation.scene), as it is now. */
export interface SceneState {
    objects: { name: string; kind: string }[];
    spots: { name: string; xy: [number, number] }[];
    /** Where on the table a free point may be, in metres. */
    table: { x: [number, number]; y: [number, number] };
    /** What x and y mean, in words. */
    frame: string;
    current: {
        gripper: string;
        object: string;
        place: string;
        /** Where the object is now, in words: at its start spot, or where the last move left it. */
        object_at: string;
        /** Whether a move can take the object where the last move left it; if not, why. */
        can_take_where_it_lies: boolean;
        why_not_where_it_lies: string | null;
    };
}

/** The conversation with the cell (Conversation.state). */
export interface ConversationState {
    /** What was said is being read: nothing else can be said until the reply. */
    waiting: boolean;
    /** The moves the last reply read, until confirmed or dismissed. */
    proposal: PlanState | null;
    scene: SceneState;
}

/** The viewport's cameras, and the stage's unit (ViewportCameras.state). */
export interface ViewState {
    /** The path of the camera the viewport looks through; null without a viewport. */
    camera: string | null;
    /** Kit's own four first, then the stage's (the wrist camera, with it). */
    cameras: CameraChoice[];
    /** The stage's unit of length as Kit's unit box names it ("m"), or "0.5 m" for one it does not
     * name; null without a stage. */
    unit: string | null;
    /** Whether Kit draws its grid; null when that cannot be told (no viewport). */
    grid: boolean | null;
}

/** What the controls show (CellControl.state), and the viewport's cameras. */
export interface CellState {
    perception: 'truth' | 'camera' | 'ros' | 'blind';
    /** Where the object's pose comes from, and why the gripper cannot change if it cannot. */
    info: string;
    gripper: string;
    object: string;
    /** The next cycle's start pose. */
    pose: number;
    /** Cycles run, or the cell is being built: the controls are off. */
    busy: boolean;
    /** For whom the cell is busy: the manual controls, or the conversation (a confirmed move); null when it is not. */
    by: 'controls' | 'conversation' | null;
    /** Why the manual controls are held, though the cell is not busy (Claude reads what was said); null when they
     * are not. */
    held: string | null;
    stopping: boolean;
    fixed_gripper: boolean;
    /** The cycle's latest step, or what the window says. */
    status: string;
    grippers: GripperChoice[];
    /** The objects offered with the chosen gripper. */
    objects: Choice[];
    /** Where the next cycles put the object down. */
    place: PlaceState;
    /** The spots; any other point on the table clear of its edge and of the arm's base can be given by x and y. */
    places: PlaceChoice[];
    view: ViewState;
    /** Null without an instruction service (cell_app.py --instructions). */
    conversation: ConversationState | null;
    /** Where the object is shown: at a start pose, or where the last confirmed move left it; null before it is shown. */
    object_at: { where: 'start' | 'where it lies'; xy: [number, number]; text: string } | null;
    /** At a start pose: why no move could take the object where the last cycle left it. */
    lies_why: string | null;
    /** How a policy's cycle stands while it runs; null otherwise (and from an older Kit, protocol 7, absent). */
    policy: PolicyProgress | null;
}

/** How a policy's cycle stands (pick_place/policy_cycle.py, PolicyCycle.progress): sent at most four times a second,
 * and when the gripper turns. */
export interface PolicyProgress {
    /** What drives the arm: replay:<folder>, or the policy server's url. */
    policy: string;
    /** What the policy is told to do. */
    instruction: string;
    /** Requests so far: each one an answer of the policy, some actions to play. */
    requests: number;
    /** The last request's time, and the mean, in milliseconds; null before the first. */
    last_ms: number | null;
    mean_ms: number | null;
    /** How many actions the last request gave. */
    actions: number | null;
    gripper: 'open' | 'closed';
    /** The tool's position in the cell, metres. */
    tool: [number, number, number];
    /** Simulated seconds since the first request, and the most the cycle is given. */
    elapsed_s: number;
    max_s: number;
}

/** What a policy did in a cycle (PolicyCycle.trace): each request, each turn of the gripper (simulated seconds since
 * the first request), and how it ended (null if it raised). */
export interface PolicyTrace {
    policy: string;
    instruction: string;
    ask_every_s: number;
    max_s: number;
    requests: { t: number; ms: number; actions: number }[];
    gripper: { t: number; to: 'close' | 'open' }[];
    end: 'done' | 'ran out of time' | 'safety stop' | null;
    cycle_s: number | null;
}

/** Every event carries the time it was sent, in seconds since the epoch. */
interface Stamped {
    at: number;
}

/** A gripper x object starts in the results list, or another place for it (named in the text unless it is
 * the green spot). */
export interface HeadingEvent extends Stamped {
    type: 'heading';
    gripper: string;
    object: string;
    text: string;
}

/** One cycle's result (cell_control.RESULT_FIELDS), with the line the panel shows. */
export interface ResultEvent extends Stamped {
    type: 'result';
    pose: number;
    ok: boolean;
    text: string;
    outcome: string;
    place_error_m: number | null;
    tilt_deg: number | null;
    est_centre_mm: number | null;
    est_rot_deg: number | null;
    grasp_index: number | null;
    detail: string | null;
    cycle_s: number | null;
    /** What the policy did, for a policy's cycle; null for the planner's (and from an older Kit, protocol 7, absent). */
    policy?: PolicyTrace | null;
}

/** Something put right before a cycle (the wrist camera moved in the stage). */
export interface WarningEvent extends Stamped {
    type: 'warning';
    text: string;
}

/** What the operator said: the line for a log ("you: ..."), and the sentence alone. */
export interface SaidEvent extends Stamped {
    type: 'said';
    text: string;
    said: string;
}

/** One request to Claude for a sentence (pick_place/instruction_server.py): a move it made the service sent back is
 * asked again. */
export interface LlmTry {
    model: string;
    /** end_turn, or refusal (declined), max_tokens (cut off). */
    stop: string;
    input_tokens: number | null;
    output_tokens: number | null;
    /** The action as Claude wrote it; missing when it declined, or its answer was not in the agreed form. */
    action?: unknown;
    /** Why the service sent that move back. */
    sent_back?: string;
}

/** How the instruction service read a sentence. */
export interface LlmDetails {
    model: string;
    seconds: number;
    tries: LlmTry[];
}

/** Claude's answer to it: the line ("Claude: ...", with why a move was not taken), the reply alone, the move
 * proposed, if any, and how the service got it (null when it did not answer). */
export interface ReplyEvent extends Stamped {
    type: 'reply';
    text: string;
    reply: string;
    /** The moves proposed, in order. */
    moves: MoveState[] | null;
    problem: string | null;
    details: LlmDetails | null;
}

/** Spots added (add_targets), each marked on the table in its colour. */
export interface TargetsEvent extends Stamped {
    type: 'targets';
    text: string;
    targets: { name: string; xy: [number, number]; colour: [number, number, number] }[];
}

/** Proposed moves confirmed: their cycles' headings and results come next. */
export interface ConfirmedEvent extends Stamped {
    type: 'confirmed';
    text: string;
    moves: MoveState[];
}

/** Proposed moves dismissed: nothing was done. */
export interface DismissedEvent extends Stamped {
    type: 'dismissed';
    text: string;
    moves: MoveState[];
}

export type CellEvent =
    | HeadingEvent | ResultEvent | WarningEvent | TargetsEvent | SaidEvent | ReplyEvent | ConfirmedEvent | DismissedEvent;

/** Kit's answer to a request, with the request's `request_id`. `ok` is missing when the request failed in
 * Kit's messaging itself. */
export interface Answer {
    request_id?: string;
    ok?: boolean;
    error?: string;
    state?: CellState;
    /** hello: the protocol Kit speaks, and the events so far. */
    protocol?: number;
    /** table_point: where the point of the view is on the table (x, y in metres), even when it cannot be a spot. */
    point?: [number, number];
    log?: CellEvent[];
}
