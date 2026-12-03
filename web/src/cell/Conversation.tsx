/**
 * The Conversation tab, in two parts: above, the scene Claude reads each sentence against, as a
 * card (what Kit sends with the next sentence); below, the chat: what was said, Claude's replies,
 * the move it read, to confirm (one cycle, with the planner) or dismiss, and how a confirmed move
 * went. Nothing is done before a move is confirmed.
 *
 * The chat also takes `/add-target-position`: a card for targets of the operator's own, each
 * clicked on the table in the viewport, named and coloured on the card, and added once confirmed
 * (targets.ts).
 */
import { useCallback, useEffect, useRef, useState } from 'react';
import type React from 'react';
import { PickLayer } from '../kit/PickLayer';
import type { Action, Answer, ConversationState, LlmDetails, PolicyProgress, PolicyTrace, SceneState } from '../kit/protocol';
import type { ViewPoint } from '../kit/viewPoint';
import { chatLines, cyclesText, detailsText, gripperText, moveText, progressLines, traceText } from './chat';
import type { Row } from './results';
import { command, matching } from './commands';
import type { CommandId } from './commands';
import { answer as cardAnswer, nextColour, nextName } from './targets';
import type { DraftTarget } from './targets';

interface Props {
    conversation: ConversationState;
    /** Every event so far: the chat takes the conversation's. */
    rows: Row[];
    live: boolean;
    /** The cell is not busy: something can be said or confirmed. */
    free: boolean;
    /** The tab is shown: only then does the viewport take clicks for new targets. */
    active: boolean;
    /** The camera the viewport looks through: a target's mark is drawn while it is the one it was clicked in. */
    camera: string | null;
    /** The names of the spots there are, which a new target's may not be. */
    spots: string[];
    /** `undo` gives the text back, if Kit would not take it. */
    onSay: (text: string, undo: () => void) => void;
    onConfirm: () => void;
    onDismiss: () => void;
    /** Confirmed moves run (the cell is busy for the conversation), and whether they stop after the one that runs. */
    running: boolean;
    stopping: boolean;
    onStop: () => void;
    /** How a policy's cycle stands while it runs, or null. */
    policy: PolicyProgress | null;
    /** Ask Kit, for the targets' card: its answer, to show on the card. */
    ask: (action: Action, args: Record<string, unknown>) => Promise<Answer>;
}

export function Conversation(props: Props) {
    return (
        <div className="conversation">
            {/* An older Kit (protocol 6) sends no scene. */}
            {props.conversation.scene && <SceneCard scene={props.conversation.scene} />}
            <Chat {...props} />
        </div>
    );
}

const xy = ([x, y]: [number, number]) => `(${x.toFixed(2)}, ${y.toFixed(2)})`;

/** What Claude is told of the cell with each sentence, as it is now. */
function SceneCard({ scene }: { scene: SceneState }) {
    const { current, table } = scene;
    return (
        <section className="scene-card" aria-label="The scene Claude reads what is said against">
            <h2>Scene <span className="dim">sent with each sentence</span></h2>
            <dl>
                <dt>Now</dt>
                <dd>{current.gripper} · {current.object} · {current.place}</dd>
                {/* An older Kit (protocol 7 before it) sends no object_at. */}
                {current.object_at && (
                    <>
                        <dt>Object</dt>
                        <dd>
                            {current.object_at}
                            <span className="dim">
                                {current.can_take_where_it_lies ? ' · a move can go on from here'
                                    : current.why_not_where_it_lies ? ` · a move starts at the start spot (${current.why_not_where_it_lies})` : ''}
                            </span>
                        </dd>
                    </>
                )}
                <dt>Objects</dt>
                <dd>
                    {scene.objects.map((o, i) => (
                        <span key={o.name} title={o.name}>{i > 0 && ' · '}{o.kind}</span>
                    ))}
                </dd>
                <dt>Spots</dt>
                <dd>{scene.spots.map((s) => `${s.name} ${xy(s.xy)}`).join(' · ')}</dd>
                <dt>Table</dt>
                <dd>x {table.x[0]} to {table.x[1]} m, y {table.y[0]} to {table.y[1]} m</dd>
                <dt>Axes</dt>
                <dd>{scene.frame}</dd>
            </dl>
        </section>
    );
}

/** The targets' card, while it is open: its targets, whether the viewport takes clicks, and why Kit would not. */
interface Card {
    targets: DraftTarget[];
    picking: boolean;
    problem: string;
    sending: boolean;
}

function Chat({ conversation, rows, live, free, active, camera, spots, onSay, onConfirm, onDismiss, running, stopping, onStop,
                 policy, ask }: Props) {
    const [text, setText] = useState('');
    const [notice, setNotice] = useState('');
    const [card, setCard] = useState<Card | null>(null);
    const [chosen, setChosen] = useState(0); // in the command list
    const [menuClosed, setMenuClosed] = useState(false); // Escape: until what is typed changes
    const ids = useRef(0);
    const { waiting, proposal } = conversation;
    const lines = chatLines(rows);
    const log = useRef<HTMLDivElement>(null);
    useEffect(() => {
        // The newest line in view, as a chat does.
        if (log.current) log.current.scrollTop = log.current.scrollHeight;
    }, [lines.length, waiting, proposal, card?.targets.length, notice]);

    const change = (to: Partial<Card>) => setCard((now) => (now ? { ...now, ...to } : now));
    const stopPicking = useCallback(() => change({ picking: false }), []);

    /** A click in the view: where it is on the table, from Kit, as a new target, or why it cannot be one. */
    const pick = (point: ViewPoint) => {
        ask('table_point', { ...point })
            .then((answer) => {
                if (!answer.ok || !answer.point) {
                    change({ problem: answer.error ?? 'Kit could not find the point on the table' });
                    return;
                }
                const at = answer.point;
                setCard((now) => now && {
                    ...now,
                    problem: '',
                    targets: [...now.targets, {
                        id: ids.current++, xy: at, mark: { ...point, camera },
                        name: nextName([...spots, ...now.targets.map((t) => t.name)]),
                        colour: nextColour(now.targets.map((t) => t.colour)),
                    }],
                });
            })
            .catch((error: Error) => change({ problem: error.message }));
    };
    const edit = (id: number, to: Partial<DraftTarget>) =>
        setCard((now) => now && { ...now, problem: '', targets: now.targets.map((t) => (t.id === id ? { ...t, ...to } : t)) });
    const remove = (id: number) => setCard((now) => now && { ...now, targets: now.targets.filter((t) => t.id !== id) });

    const confirmTargets = () => {
        if (!card || card.targets.length === 0 || card.sending) return;
        change({ sending: true, picking: false });
        const targets = card.targets.map((t) => ({ name: t.name, x: t.xy[0], y: t.xy[1], colour: t.colour }));
        ask('add_targets', { targets })
            .then((answer) => {
                if (answer.ok) setCard(null);
                else change({ sending: false, problem: answer.error ?? 'Kit could not add the targets' });
            })
            .catch((error: Error) => change({ sending: false, problem: error.message }));
    };

    const canSay = free && !waiting;
    const send = () => {
        const said = text.trim();
        if (!said) return;
        setNotice('');
        if (card) { // what is typed answers the card
            const to = cardAnswer(said);
            if (to === 'confirm') confirmTargets();
            else if (to === 'cancel') setCard(null);
            else change({ problem: 'Type 確認 (or confirm) to add the targets, 取消 (or cancel) to drop them' });
            if (to) setText('');
            return;
        }
        const asked = command(said);
        if (asked === 'unknown') {
            setNotice(`There is no command ${said.split(/\s/)[0]}: type / for the list`);
            return;
        }
        if (asked) {
            run(asked);
            return;
        }
        if (!canSay) return;
        setText('');
        onSay(said, () => setText(said));
    };

    /** A command, chosen in the list or typed out. */
    const run = (id: CommandId) => {
        setText('');
        setNotice('');
        if (id === 'add-targets') setCard({ targets: [], picking: true, problem: '', sending: false });
    };
    const menu = card || menuClosed ? [] : matching(text);
    const highlighted = Math.min(chosen, Math.max(menu.length - 1, 0));
    const type = (value: string) => {
        setText(value);
        setChosen(0);
        setMenuClosed(false);
    };
    const key = (event: React.KeyboardEvent<HTMLInputElement>) => {
        if (menu.length > 0) {
            if (event.key === 'ArrowDown' || event.key === 'ArrowUp') {
                event.preventDefault();
                setChosen((highlighted + (event.key === 'ArrowDown' ? 1 : menu.length - 1)) % menu.length);
                return;
            }
            if (event.key === 'Enter') {
                event.preventDefault();
                run(menu[highlighted].id);
                return;
            }
            if (event.key === 'Tab') {
                event.preventDefault();
                type(menu[highlighted].name);
                return;
            }
            if (event.key === 'Escape') {
                setMenuClosed(true);
                return;
            }
        }
        if (event.key === 'Enter') send();
    };

    const marks = (card?.targets ?? []).filter((t) => t.mark.camera === camera)
        .map((t) => ({ u: t.mark.u, v: t.mark.v, colour: t.colour, label: t.name }));

    return (
        <section className="chat" aria-label="Conversation with the cell">
            <div className="chat-log" ref={log}>
                {lines.length === 0 && !waiting && !card && (
                    <p className="chat-empty">
                        Say what the cell should do, in any language. Claude reads it against the scene above, and proposes a move
                        for you to confirm. Type / for commands, such as picking targets of your own.
                    </p>
                )}
                {lines.map((line) => {
                    if (line.who === 'note') {
                        if (!line.policy) return <p key={line.key} className={`chat-note ${line.tone}`}>{line.text}</p>;
                        return (
                            <div key={line.key} className="chat-note-box">
                                <p className={`chat-note ${line.tone}`}>{line.text}</p>
                                <PolicyDetailsBox trace={line.policy} why={line.why ?? null} />
                            </div>
                        );
                    }
                    return (
                        <div key={line.key} className={`bubble ${line.who}`}>
                            {line.text}
                            {line.who === 'claude' && line.problem && <span className="why">{line.problem}</span>}
                            {line.who === 'claude' && line.details && <LlmDetailsBox details={line.details} />}
                        </div>
                    );
                })}
                {waiting && <div className="bubble claude typing">Claude is reading it<span className="dots" /></div>}
                {proposal && (
                    <div className="proposal-card">
                        <span className="dim">{proposal.moves.length === 1 ? 'Proposed move' : 'Proposed plan'}, {cyclesText(proposal.moves.length)}</span>
                        {proposal.moves.length === 1 ? <strong title={proposal.text}>{moveText(proposal.moves[0])}</strong> : (
                            <ol className="plan" title={proposal.text}>
                                {proposal.moves.map((m, i) => <li key={i}>{moveText(m)}</li>)}
                            </ol>
                        )}
                        <span className="proposal-buttons">
                            <button type="button" disabled={!free || waiting} onClick={onConfirm}>Confirm</button>
                            <button type="button" disabled={!live} onClick={onDismiss}>Dismiss</button>
                        </span>
                    </div>
                )}
                {running && policy && <PolicyCard progress={policy} />}
                {running && (
                    <p className="chat-note dim">
                        Carrying out the confirmed moves{' '}
                        <button type="button" disabled={!live || stopping} onClick={onStop}>
                            {stopping ? 'Stopping after this move' : 'Stop after this move'}
                        </button>
                    </p>
                )}
                {card && (
                    <TargetCard card={card} free={free} onEdit={edit} onRemove={remove} onConfirm={confirmTargets}
                                onCancel={() => setCard(null)} onPicking={(picking) => change({ picking })} />
                )}
                {notice && <p className="chat-note bad">{notice}</p>}
            </div>
            <div className="chat-input">
                {menu.length > 0 && (
                    <ul className="command-menu" role="listbox" aria-label="Commands">
                        {menu.map((c, i) => (
                            <li key={c.id} role="option" aria-selected={i === highlighted}
                                className={i === highlighted ? 'chosen' : undefined}
                                onMouseEnter={() => setChosen(i)}
                                onMouseDown={(event) => {
                                    event.preventDefault(); // the input keeps the focus
                                    run(c.id);
                                }}>
                                <span className="command-name">{c.name}</span>
                                <span className="dim">{c.hint}</span>
                            </li>
                        ))}
                        <li className="command-keys dim" aria-hidden="true">↑↓ to choose · Enter to run · Tab to complete · Esc to close</li>
                    </ul>
                )}
                <input type="text" value={text} disabled={!live || (!card && waiting)} aria-label="Say"
                       role="combobox" aria-expanded={menu.length > 0} aria-autocomplete="list"
                       placeholder={card ? 'Type 確認 to add them, 取消 to drop them'
                           : waiting ? 'Claude is reading...' : 'put the mug on the blue spot, or / for commands'}
                       onChange={(e) => type(e.target.value)} onKeyDown={key} />
                <button type="button" disabled={!live || !text.trim() || (!card && !canSay && !text.trim().startsWith('/'))}
                        onClick={send}>Send</button>
            </div>
            {card?.picking && active && live && (
                <PickLayer hint="Click points on the table for new targets: each click adds one. Esc stops." onPoint={pick}
                           onCancel={stopPicking} marks={marks} />
            )}
        </section>
    );
}

/** A policy's cycle as it goes: what drives the arm, what it was told, its requests, the gripper and the tool, and the
 * time gone. */
function PolicyCard({ progress }: { progress: PolicyProgress }) {
    return (
        <div className="policy-card" aria-label="The policy at work" aria-live="polite">
            <span className="dim">{progress.policy} drives the arm</span>
            <strong>&ldquo;{progress.instruction}&rdquo;</strong>
            {progressLines(progress).map((line) => <span key={line}>{line}</span>)}
            <progress max={progress.max_s} value={progress.elapsed_s} />
        </div>
    );
}

const SHOWN_REQUESTS = 40; // a policy's requests listed under a result; the rest are counted

/** What the policy did in a cycle, folded under its result: each request's time and actions, the gripper's turns, how
 * it ended. */
function PolicyDetailsBox({ trace, why }: { trace: PolicyTrace; why: string | null }) {
    const shown = trace.requests.slice(0, SHOWN_REQUESTS);
    return (
        <details className="llm-details policy-details">
            <summary>details</summary>
            <p>{traceText(trace)}</p>
            {why && <span className="why">{why}</span>}
            <p>&ldquo;{trace.instruction}&rdquo; · asked every {trace.ask_every_s} s · {gripperText(trace)}</p>
            <ol className="policy-requests">
                {shown.map((r, i) => <li key={i}>{r.t.toFixed(1)} s · {r.ms} ms · {r.actions} {r.actions === 1 ? 'action' : 'actions'}</li>)}
            </ol>
            {trace.requests.length > shown.length && <p>and {trace.requests.length - shown.length} more requests</p>}
        </details>
    );
}

/** How the instruction service read the sentence, folded: each request to Claude, its tokens, and the action as
 * Claude wrote it, with why the service sent it back. */
function LlmDetailsBox({ details }: { details: LlmDetails }) {
    return (
        <details className="llm-details">
            <summary>details</summary>
            <p>{detailsText(details)}</p>
            {details.tries.map((t, i) => (
                <div key={i} className="llm-try">
                    <span className="dim">
                        request {i + 1}: {t.stop}
                        {t.input_tokens !== null && ` · ${t.input_tokens} in / ${t.output_tokens ?? 0} out tokens`}
                        {t.model !== details.model && ` · answered by ${t.model}`}
                    </span>
                    {t.action !== undefined && <pre>{JSON.stringify(t.action, null, 1)}</pre>}
                    {t.sent_back && <span className="why">sent back: {t.sent_back}</span>}
                </div>
            ))}
        </details>
    );
}

interface CardProps {
    card: Card;
    free: boolean;
    onEdit: (id: number, to: Partial<DraftTarget>) => void;
    onRemove: (id: number) => void;
    onConfirm: () => void;
    onCancel: () => void;
    onPicking: (picking: boolean) => void;
}

/** New targets, as they are clicked: each with its colour and name to change, or to take off the card. */
function TargetCard({ card, free, onEdit, onRemove, onConfirm, onCancel, onPicking }: CardProps) {
    const { targets, picking, problem, sending } = card;
    return (
        <div className="target-card" aria-label="New targets">
            <strong>New targets</strong>
            <span className="dim">
                {picking ? 'Click points on the table in the viewport, through any camera; each click adds one.'
                    : 'Picking stopped: Pick more to add others.'}
            </span>
            {targets.map((t) => (
                <div key={t.id} className="target-row">
                    <input type="color" value={t.colour} aria-label={`Colour of ${t.name}`}
                           onChange={(e) => onEdit(t.id, { colour: e.target.value })} />
                    <input type="text" value={t.name} aria-label="Name" maxLength={20}
                           onChange={(e) => onEdit(t.id, { name: e.target.value })} />
                    <span className="target-xy">{xy(t.xy)}</span>
                    <button type="button" aria-label={`Take ${t.name} off`} title="Take it off the card"
                            onClick={() => onRemove(t.id)}>×</button>
                </div>
            ))}
            {problem && <span className="bad">{problem}</span>}
            <span className="proposal-buttons">
                <button type="button" onClick={() => onPicking(!picking)}>{picking ? 'Stop picking' : 'Pick more'}</button>
                <button type="button" disabled={!free || sending || targets.length === 0} onClick={onConfirm}>
                    Confirm{targets.length > 0 && ` ${targets.length}`}
                </button>
                <button type="button" onClick={onCancel}>Cancel</button>
            </span>
        </div>
    );
}
