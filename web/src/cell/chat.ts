/**
 * The conversation as a chat, from Kit's events (pick_place/conversation.py): what was said, Claude's
 * replies, what became of each proposed move, how a confirmed move's cycle went (the first result
 * after it), and the targets added. The results list shows the cycles; the chat, the conversation.
 */
import type { LlmDetails, MoveState, PolicyProgress, PolicyTrace, ResultEvent } from '../kit/protocol';
import type { Row } from './results';

export type ChatLine =
    | { key: number; who: 'you'; text: string }
    | { key: number; who: 'claude'; text: string; problem: string | null; details: LlmDetails | null }
    | { key: number; who: 'note'; text: string; tone: 'good' | 'bad' | 'dim'; policy?: PolicyTrace; why?: string };

/** A move in words: "the toy block to the blue spot", "the mug from where it lies to the t2 spot" (an older Kit,
 * protocol 6, sends only its text). */
export function moveText(move: MoveState): string {
    if (!move.kind || !move.where) return move.text;
    return `the ${move.kind}${move.from === 'where_it_lies' ? ' from where it lies' : ''} to ${move.where}`;
}

/** Moves in order, in words: "the toy block to the blue spot, then the mug to (0.500, 0.650)". */
export function planText(moves: MoveState[]): string {
    return moves.map(moveText).join(', then ');
}

/** How many cycles moves take: one each. */
export function cyclesText(n: number): string {
    return n === 1 ? 'in one cycle' : `in ${n} cycles, one a move`;
}

/** How the service read a sentence, in one line: "claude-opus-5-5 · 2.4 s · 2 requests · 3792 in / 184 out tokens". */
export function detailsText(details: LlmDetails): string {
    const sum = (key: 'input_tokens' | 'output_tokens') => details.tries.reduce((n, t) => n + (t[key] ?? 0), 0);
    const requests = details.tries.length === 1 ? '1 request' : `${details.tries.length} requests`;
    return `${details.model} · ${details.seconds.toFixed(1)} s · ${requests} · ${sum('input_tokens')} in / ${sum('output_tokens')} out tokens`;
}

/** How a cycle went, in short: "placed, 0.3 mm from the target". */
export function outcomeText(result: ResultEvent): string {
    return result.place_error_m === null ? result.outcome : `${result.outcome}, ${(result.place_error_m * 1000).toFixed(1)} mm from the target`;
}

/** How a policy's cycle stands, line by line: "request 12 · 104 ms (mean 98) · 10 actions", "gripper closed · tool at
 * (0.82, 0.11, 0.24)", "5.1 of at most 40 s". */
export function progressLines(p: PolicyProgress): string[] {
    const times = p.last_ms === null ? 'waiting for the first answer' : `${p.last_ms} ms (mean ${p.mean_ms})`;
    const actions = p.actions === null ? '' : ` · ${p.actions} ${p.actions === 1 ? 'action' : 'actions'}`;
    return [
        `request ${p.requests} · ${times}${actions}`,
        `gripper ${p.gripper} · tool at (${p.tool.map((v) => v.toFixed(2)).join(', ')})`,
        `${p.elapsed_s.toFixed(1)} of at most ${p.max_s} s`,
    ];
}

/** What a policy did, in one line: "replay:demos · 23 requests · 98 ms mean, 140 ms most · done after 9.5 s". */
export function traceText(t: PolicyTrace): string {
    const ms = t.requests.map((r) => r.ms);
    const requests = ms.length === 1 ? '1 request' : `${ms.length} requests`;
    const times = ms.length === 0 ? '' : ` · ${Math.round(ms.reduce((a, b) => a + b, 0) / ms.length)} ms mean, ${Math.max(...ms)} ms most`;
    const end = t.end === null ? 'stopped by an error' : t.cycle_s === null ? t.end : `${t.end} after ${t.cycle_s} s`;
    return `${t.policy} · ${requests}${times} · ${end}`;
}

/** The gripper's turns: "closed at 3.0 s, opened at 5.5 s". */
export function gripperText(t: PolicyTrace): string {
    if (t.gripper.length === 0) return 'the gripper never turned';
    return t.gripper.map((g) => `${g.to === 'close' ? 'closed' : 'opened'} at ${g.t.toFixed(1)} s`).join(', ');
}

export function chatLines(rows: Row[]): ChatLine[] {
    const lines: ChatLine[] = [];
    let moves = 0; // of the confirmed moves, how many results are still to come
    let of = 0; // how many moves were confirmed
    for (const { key, event } of rows) {
        switch (event.type) {
            case 'said': // an older Kit (protocol 6) sends only the line
                moves = 0; // what was left of a stopped plan's results is not to come
                lines.push({ key, who: 'you', text: event.said ?? event.text.replace(/^you: /, '') });
                break;
            case 'reply':
                lines.push({ key, who: 'claude', text: event.reply || '(no answer)', problem: event.problem,
                             details: event.details ?? null }); // an older Kit sends none
                break;
            case 'confirmed':
                moves = of = event.moves.length;
                lines.push({ key, who: 'note', text: `Confirmed: ${planText(event.moves)}, ${cyclesText(of)}`, tone: 'dim' });
                break;
            case 'dismissed':
                lines.push({ key, who: 'note', text: `Dismissed: ${planText(event.moves)}`, tone: 'dim' });
                break;
            case 'targets':
                lines.push({ key, who: 'note', text: `Targets added: ${event.targets.map((t) => t.name).join(', ')}`, tone: 'good' });
                break;
            case 'result':
                if (moves > 0) {
                    const which = of > 1 ? `move ${of - moves + 1}: ` : '';
                    moves -= 1;
                    lines.push({ key, who: 'note', text: which + outcomeText(event), tone: event.ok ? 'good' : 'bad',
                                 ...(event.policy ? { policy: event.policy } : {}),
                                 ...(event.policy && !event.ok && event.detail ? { why: event.detail } : {}) });
                }
                break;
        }
    }
    return lines;
}
