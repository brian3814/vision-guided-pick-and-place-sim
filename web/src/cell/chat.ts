/**
 * The conversation as a chat, from Kit's events (pick_place/conversation.py): what was said, Claude's
 * replies, what became of each proposed move, how a confirmed move's cycle went (the first result
 * after it), and the targets added. The results list shows the cycles; the chat, the conversation.
 */
import type { LlmDetails, MoveState, ResultEvent } from '../kit/protocol';
import type { Row } from './results';

export type ChatLine =
    | { key: number; who: 'you'; text: string }
    | { key: number; who: 'claude'; text: string; problem: string | null; details: LlmDetails | null }
    | { key: number; who: 'note'; text: string; tone: 'good' | 'bad' | 'dim' };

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
                    lines.push({ key, who: 'note', text: which + outcomeText(event), tone: event.ok ? 'good' : 'bad' });
                }
                break;
        }
    }
    return lines;
}
