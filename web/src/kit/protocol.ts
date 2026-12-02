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
// confirm and dismiss actions, the said and reply events)
export const PROTOCOL = 6;
export const REQUEST = 'cell:request';
export const RESPONSE = 'cell:response';
export const EVENT = 'cell:event';
export const STATE = 'cell:state';

/** The actions, and what each takes: hello, gripper {name}, object {name}, pose {pose}, place {spot}
 * or {x, y} (a point on the table, in metres), place_at {u, v} (a point of the view, from its left and
 * top, as shares of its width and height: the point of the table Kit's viewport shows there), run {n},
 * stop, camera {path}; with an instruction service, say {text, language}, confirm, dismiss. */
export type Action =
    | 'hello' | 'gripper' | 'object' | 'pose' | 'place' | 'place_at' | 'run' | 'stop' | 'camera'
    | 'say' | 'confirm' | 'dismiss';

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

/** A named spot the object can be put down on. */
export interface PlaceChoice extends Choice {
    xy: [number, number];
}

/** A move read from what was said, for the operator to confirm: the object put down at the place, in one cycle. */
export interface MoveState {
    object: string;
    place: { spot: string | null; xy: [number, number] };
    /** "toy to the blue spot" */
    text: string;
}

/** The conversation with the cell (Conversation.state). */
export interface ConversationState {
    /** What was said is being read: nothing else can be said until the reply. */
    waiting: boolean;
    /** The move the last reply read, until confirmed or dismissed. */
    proposal: MoveState | null;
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
}

/** Something put right before a cycle (the wrist camera moved in the stage). */
export interface WarningEvent extends Stamped {
    type: 'warning';
    text: string;
}

/** What the operator said, as the results list shows it ("you: ..."). */
export interface SaidEvent extends Stamped {
    type: 'said';
    text: string;
}

/** Claude's answer to it: the line ("Claude: ...", with why a move was not taken), the reply alone, and the move
 * proposed, if any. */
export interface ReplyEvent extends Stamped {
    type: 'reply';
    text: string;
    reply: string;
    move: MoveState | null;
    problem: string | null;
}

export type CellEvent = HeadingEvent | ResultEvent | WarningEvent | SaidEvent | ReplyEvent;

/** Kit's answer to a request, with the request's `request_id`. `ok` is missing when the request failed in
 * Kit's messaging itself. */
export interface Answer {
    request_id?: string;
    ok?: boolean;
    error?: string;
    state?: CellState;
    /** hello: the protocol Kit speaks, and the events so far. */
    protocol?: number;
    log?: CellEvent[];
}
