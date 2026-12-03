/**
 * The cell's panel, as Kit's (cell_app.py's Panel): gripper, object, start pose, place, Run 1 cycle,
 * Run 5 cycles, Stop after this cycle, the cycle's latest step, and the results so far (a bar at the
 * bottom, opened upward: ResultsDrawer.tsx). It draws
 * Kit's state and events; its controls ask Kit to act, and Kit's state then says what happened.
 * The page alone can also pick the place by clicking it in the viewport, and, with an instruction
 * service, tell the cell what to do in a sentence: then the panel has two tabs, Manual and
 * Conversation, and while one is at work the other's controls are off (and Kit refuses them).
 */
import { useCallback, useEffect, useState } from 'react';
import type { FocusEvent, KeyboardEvent } from 'react';
import { PickLayer } from '../kit/PickLayer';
import type { Kit } from '../kit/useKit';
import type { Action, CellState } from '../kit/protocol';
import type { ViewPoint } from '../kit/viewPoint';
import { Conversation } from './Conversation';
import type { Results, Row } from './results';
import { ResultsDrawer } from './ResultsDrawer';

interface Props {
    kit: Kit;
    results: Results;
}

export function Panel({ kit, results }: Props) {
    return (
        <aside className="panel">
            <div className="panel-body">
                <h1>Pick-and-place cell</h1>
                {kit.state ? <Controls kit={kit} state={kit.state} rows={results.rows} /> : <p className="faint">{kit.info}</p>}
            </div>
            <ResultsDrawer results={results} />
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

type Tab = 'manual' | 'talk';

/**
 * Who acts now: the controls (cycles run, or the cell is being built, from the Manual tab) or the
 * conversation (Claude reads what was said, or the confirmed move's cycle runs). While one acts,
 * Kit refuses the other, and its tab's controls are off.
 */
function acting(state: CellState): Tab | null {
    if (state.busy) return state.by === 'conversation' ? 'talk' : 'manual';
    if (state.conversation?.waiting || state.held) return 'talk';
    return null;
}

const NAMES: Record<Tab, string> = { manual: 'Manual', talk: 'Conversation' };

function Controls({ kit, state, rows }: { kit: Kit; state: CellState; rows: Row[] }) {
    const [problem, setProblem] = useState('');
    const [tab, setTab] = useState<Tab>('manual');
    const live = kit.status === 'live';
    const now = acting(state);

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

    // Null without an instruction service, and an older Kit (protocol 5) sends none: then the manual controls alone.
    const conversation = state.conversation ?? null;
    return (
        <div className="controls">
            <p className="dim">{state.info}</p>
            {conversation && (
                <div className="tabs" role="tablist">
                    {(['manual', 'talk'] as Tab[]).map((t) => (
                        <button key={t} type="button" role="tab" aria-selected={tab === t} className={tab === t ? 'tab chosen' : 'tab'}
                                onClick={() => setTab(t)}>
                            {NAMES[t]}
                            {now === t && <span className="acting" title="at work now" />}
                        </button>
                    ))}
                </div>
            )}
            {/* Both stay mounted, so what was typed in one is still there on coming back. */}
            <div hidden={conversation !== null && tab !== 'manual'} className="tab-body">
                {now === 'talk' && (
                    <p className="dim">
                        The conversation is at work ({state.busy ? 'its move runs' : 'Claude is reading'}): the manual controls are off
                        until it is done.
                    </p>
                )}
                <ManualControls state={state} live={live} act={act} />
            </div>
            {conversation && (
                <div hidden={tab !== 'talk'} className="tab-body grow">
                    {now === 'manual' && (
                        <p className="dim">The manual controls are at work: nothing can be said or confirmed until they are done.</p>
                    )}
                    <Conversation conversation={conversation} rows={rows} live={live} free={live && !state.busy}
                                  active={tab === 'talk'} camera={state.view?.camera ?? null} spots={state.places.map((p) => p.name)}
                                  onSay={(text, undo) => act('say', { text, language: navigator.language }, undo)}
                                  onConfirm={() => act('confirm')} onDismiss={() => act('dismiss')}
                                  running={state.busy && state.by === 'conversation'} stopping={state.stopping}
                                  onStop={() => act('stop')} policy={state.policy ?? null}
                                  ask={(action, args) => kit.request(action, args)} />
                </div>
            )}
            <p className="status">{state.status}</p>
            {problem && <p className="bad">{problem}</p>}
        </div>
    );
}

/** Gripper, object, start pose, place, and running cycles: off while the cell is busy or the conversation is at work. */
function ManualControls({ state, live, act }: { state: CellState; live: boolean; act: Act }) {
    const [gripper, showGripper] = useShown(state.gripper, state.busy, state.status);
    const [object, showObject] = useShown(state.object, state.busy, state.status);
    const [pose, setPose] = useState(String(state.pose));
    useEffect(() => setPose(String(state.pose)), [state.pose]);
    // held: an older Kit (protocol 6) sends none.
    const idle = live && !state.busy && !state.held;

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
        <>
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
                <button type="button" disabled={!live || !state.busy || state.by === 'conversation' || state.stopping}
                        onClick={() => act('stop')}>
                    Stop after this cycle
                </button>
            </div>
        </>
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
