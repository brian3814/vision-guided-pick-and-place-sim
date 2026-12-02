/**
 * The cell's panel, as Kit's (cell_app.py's Panel): gripper, object, start pose, place, Run 1 cycle,
 * Run 5 cycles, Stop after this cycle, the cycle's latest step, and the results so far. It draws
 * Kit's state and events; its controls ask Kit to act, and Kit's state then says what happened.
 * The page alone can also pick the place by clicking it in the viewport, and, with an instruction
 * service, tell the cell what to do in a sentence.
 */
import { useCallback, useEffect, useRef, useState } from 'react';
import type { FocusEvent, KeyboardEvent } from 'react';
import { PickLayer } from '../kit/PickLayer';
import type { Kit } from '../kit/useKit';
import type { Action, CellState, ConversationState } from '../kit/protocol';
import type { ViewPoint } from '../kit/viewPoint';
import { details, look } from './results';
import type { Results } from './results';

interface Props {
    kit: Kit;
    results: Results;
}

export function Panel({ kit, results }: Props) {
    return (
        <aside className="panel">
            <h1>Pick-and-place cell</h1>
            {kit.state ? <Controls kit={kit} state={kit.state} /> : <p className="faint">{kit.info}</p>}
            <p className="dim">Results (start pose: outcome, place error; with the camera: how far off the found pose was)</p>
            <ResultsList results={results} />
        </aside>
    );
}

/**
 * What a list shows: what Kit has, except while Kit is busy, when it keeps what the user chose (a
 * gripper being built stays shown), as Kit's panel does. `stamp` changes whenever Kit says something
 * new; an answer that repeats the state changes nothing.
 */
function useShown(actual: string, busy: boolean, stamp: string): [string, (value: string) => void] {
    const [shown, setShown] = useState(actual);
    useEffect(() => {
        if (!busy) setShown(actual);
    }, [actual, busy, stamp]);
    return [shown, setShown];
}

/** Ask Kit; say why if it would not. `undo` puts back what the control showed. */
type Act = (action: Action, args?: Record<string, unknown>, undo?: () => void) => void;

function Controls({ kit, state }: { kit: Kit; state: CellState }) {
    const [problem, setProblem] = useState('');
    const [gripper, showGripper] = useShown(state.gripper, state.busy, state.status);
    const [object, showObject] = useShown(state.object, state.busy, state.status);
    const [pose, setPose] = useState(String(state.pose));
    useEffect(() => setPose(String(state.pose)), [state.pose]);

    const live = kit.status === 'live';
    const idle = live && !state.busy;

    const act: Act = (action, args, undo) => {
        setProblem('');
        kit.request(action, args)
            .then((answer) => {
                if (answer.ok) return;
                setProblem(answer.error ?? `Kit could not ${action}`);
                undo?.();
            })
            .catch((error: Error) => {
                setProblem(error.message);
                undo?.();
            });
    };

    const chooseGripper = (name: string) => {
        showGripper(name);
        act('gripper', { name }, () => showGripper(state.gripper));
    };
    const chooseObject = (name: string) => {
        showObject(name);
        act('object', { name }, () => showObject(state.object));
    };
    const commitPose = () => {
        const n = Number(pose);
        if (pose.trim() === '' || !Number.isInteger(n) || n < 0) setPose(String(state.pose));
        else if (n !== state.pose) act('pose', { pose: n }, () => setPose(String(state.pose)));
    };
    const poseKey = (event: KeyboardEvent<HTMLInputElement>) => {
        if (event.key === 'Enter') commitPose();
        if (event.key === 'Escape') setPose(String(state.pose));
    };

    return (
        <div className="controls">
            <p className="dim">{state.info}</p>
            <label>
                Gripper
                <select value={gripper} disabled={!idle || state.fixed_gripper} onChange={(e) => chooseGripper(e.target.value)}>
                    {state.grippers.map((g) => (
                        <option key={g.name} value={g.name} disabled={!g.usable}>
                            {g.text}
                        </option>
                    ))}
                </select>
            </label>
            <label>
                Object
                <select value={object} disabled={!idle} onChange={(e) => chooseObject(e.target.value)}>
                    {state.objects.map((o) => (
                        <option key={o.name} value={o.name}>
                            {o.text}
                        </option>
                    ))}
                </select>
            </label>
            <div className="pose">
                <label>
                    Start pose
                    <input type="number" min={0} step={1} value={pose} disabled={!idle} onChange={(e) => setPose(e.target.value)}
                           onBlur={commitPose} onKeyDown={poseKey} />
                </label>
                <span className="dim">seeded: the same number puts the object at the same place and turn</span>
            </div>
            {/* An older Kit (protocol 3) sends no place. */}
            {state.place && <PlaceControls state={state} idle={idle} act={act} />}
            <div className="buttons">
                <button type="button" disabled={!idle} onClick={() => act('run', { n: 1 })}>Run 1 cycle</button>
                <button type="button" disabled={!idle} onClick={() => act('run', { n: 5 })}>Run 5 cycles</button>
                <button type="button" disabled={!live || !state.busy || state.stopping} onClick={() => act('stop')}>
                    Stop after this cycle
                </button>
            </div>
            <p className="status">{state.status}</p>
            {problem && <p className="bad">{problem}</p>}
            {/* Null without an instruction service; an older Kit (protocol 5) sends none. */}
            {state.conversation && <ConversationControls conversation={state.conversation} live={live} idle={idle} act={act} />}
        </div>
    );
}

/**
 * Telling the cell what to do: what is typed goes to Claude through Kit (sent on Enter), and its
 * reply comes into the results list. A move it reads is shown, to be confirmed (one cycle, with
 * the planner) or dismissed; nothing is done before.
 */
function ConversationControls({ conversation, live, idle, act }:
                              { conversation: ConversationState; live: boolean; idle: boolean; act: Act }) {
    const [text, setText] = useState('');
    const { waiting, proposal } = conversation;
    const send = () => {
        const said = text.trim();
        if (!said || waiting) return;
        setText('');
        act('say', { text: said, language: navigator.language }, () => setText(said));
    };
    return (
        <div className="talk">
            <label>
                Say
                <span className="talk-row">
                    <input type="text" value={text} disabled={!live || waiting} placeholder="put the mug on the blue spot"
                           onChange={(e) => setText(e.target.value)}
                           onKeyDown={(e) => {
                               if (e.key === 'Enter') send();
                           }} />
                    <button type="button" disabled={!live || waiting || !text.trim()} onClick={send}>Send</button>
                </span>
            </label>
            {waiting && <p className="dim">Claude is reading it...</p>}
            {proposal && (
                <div className="proposal">
                    <span>{proposal.text}, in one cycle?</span>
                    <button type="button" disabled={!idle} onClick={() => act('confirm')}>Confirm</button>
                    <button type="button" disabled={!live} onClick={() => act('dismiss')}>Dismiss</button>
                </div>
            )}
        </div>
    );
}

/** The place list's value for a point given by x and y. */
const POINT = '';

/**
 * Where the object is put down: a spot from the list, a point by x and y, or a point of the table
 * clicked in the viewport, through whichever camera it looks through (Kit puts the click on the table).
 */
function PlaceControls({ state, idle, act }: { state: CellState; idle: boolean; act: Act }) {
    const [place, showPlace] = useShown(state.place.spot ?? POINT, state.busy, state.status);
    const [px, py] = state.place.xy;
    const [x, setX] = useState(String(px));
    const [y, setY] = useState(String(py));
    useEffect(() => {
        setX(String(px));
        setY(String(py));
    }, [px, py]);
    const [picking, setPicking] = useState(false);
    useEffect(() => {
        if (!idle) setPicking(false);
    }, [idle]);
    const stopPicking = useCallback(() => setPicking(false), []);
    const pick = (point: ViewPoint) => {
        setPicking(false);
        act('place_at', point);
    };

    /** A spot, or a point: where the spot was, until x and y are given. */
    const choosePlace = (name: string) => {
        showPlace(name);
        act('place', name === POINT ? { x: px, y: py } : { spot: name }, () => showPlace(state.place.spot ?? POINT));
    };
    const pointBack = () => {
        setX(String(px));
        setY(String(py));
    };
    /** The point in x and y, if either changed. */
    const commitPoint = () => {
        const [nx, ny] = [Number(x), Number(y)];
        if (x.trim() === '' || y.trim() === '' || !Number.isFinite(nx) || !Number.isFinite(ny)) pointBack();
        else if (nx !== px || ny !== py) act('place', { x: nx, y: ny }, pointBack);
    };
    const pointKey = (event: KeyboardEvent<HTMLInputElement>) => {
        if (event.key === 'Enter') commitPoint();
        if (event.key === 'Escape') pointBack();
    };
    /** Sent when x and y are left, not when moving from one to the other. */
    const leavePoint = (event: FocusEvent<HTMLDivElement>) => {
        if (!event.currentTarget.contains(event.relatedTarget as Node | null)) commitPoint();
    };

    return (
        <>
            <label>
                Place
                <select value={place} disabled={!idle} onChange={(e) => choosePlace(e.target.value)}>
                    {state.places.map((p) => (
                        <option key={p.name} value={p.name}>
                            {p.text}
                        </option>
                    ))}
                    <option value={POINT}>a point on the table</option>
                </select>
            </label>
            <div className="pose" onBlur={leavePoint}>
                <label>
                    x (m)
                    <input type="number" step={0.01} value={x} disabled={!idle} onChange={(e) => setX(e.target.value)}
                           onKeyDown={pointKey} />
                </label>
                <label>
                    y (m)
                    <input type="number" step={0.01} value={y} disabled={!idle} onChange={(e) => setY(e.target.value)}
                           onKeyDown={pointKey} />
                </label>
                <span className="dim">x forward from the arm's base, y to its left; sent on Enter, or when both are left</span>
            </div>
            <div className="pose">
                <button type="button" disabled={!idle} onClick={() => setPicking(!picking)}>
                    {picking ? 'Cancel' : 'Pick in the view'}
                </button>
                <span className="dim">or click the point on the table in the viewport, through any camera</span>
            </div>
            {picking && <PickLayer hint="Click the table where the object goes. Esc cancels." onPoint={pick} onCancel={stopPicking} />}
        </>
    );
}

function ResultsList({ results }: { results: Results }) {
    const box = useRef<HTMLDivElement>(null);
    useEffect(() => {
        // Show the newest line, as a log does.
        if (box.current) box.current.scrollTop = box.current.scrollHeight;
    }, [results.next]);
    return (
        <div className="results" ref={box}>
            {results.rows.map(({ key, event }) => (
                <div key={key} className={`row ${look(event)}`} title={details(event)}>
                    {event.text}
                </div>
            ))}
        </div>
    );
}
