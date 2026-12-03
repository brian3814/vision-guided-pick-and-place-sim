import { describe, expect, it } from 'vitest';
import type { CellEvent, MoveState, ResultEvent } from '../kit/protocol';
import { chatLines, detailsText, moveText, outcomeText } from './chat';

const MOVE: MoveState = {
    object: 'toy_block_6MPL7NVFVU', kind: 'toy block', place: { spot: 'blue', xy: [0.5, 0.55] }, where: 'the blue spot', from: 'start',
    text: 'toy_block_6MPL7NVFVU to the blue spot',
};

function result(pose: number, outcome: string, place_error_m: number | null): ResultEvent {
    return {
        type: 'result', pose, ok: outcome === 'placed', text: `${pose}   ${outcome}`, outcome, place_error_m, tilt_deg: null,
        est_centre_mm: null, est_rot_deg: null, grasp_index: null, detail: null, cycle_s: null, at: 1,
    };
}

const rows = (events: CellEvent[]) => events.map((event, key) => ({ key, event }));

describe('the conversation as a chat', () => {
    it('says a move with what the object is and where it goes', () => {
        expect(moveText(MOVE)).toBe('the toy block to the blue spot');
        expect(moveText({ ...MOVE, from: 'where_it_lies' })).toBe('the toy block from where it lies to the blue spot');
    });

    it('says how a cycle went, with the place error when there is one', () => {
        expect(outcomeText(result(0, 'placed', 0.0003))).toBe('placed, 0.3 mm from the target');
        expect(outcomeText(result(0, 'dropped_lift', null))).toBe('dropped_lift');
    });

    it('takes the outcome of a confirmed move, and leaves out the cycles run from the controls', () => {
        const lines = chatLines(rows([
            result(0, 'placed', 0.001),
            { type: 'said', text: 'you: toy to blue', said: 'toy to blue', at: 1 },
            { type: 'reply', text: 'Claude: ok', reply: 'ok', moves: [MOVE], problem: null, details: null, at: 1 },
            { type: 'confirmed', text: 'confirmed: ...', moves: [MOVE], at: 1 },
            { type: 'heading', gripper: 'g', object: 'o', text: 'G x O, to the blue spot', at: 1 },
            result(1, 'tracking', 0.0151),
            result(2, 'placed', 0.0002),
        ]));
        expect(lines.map(({ key: _key, ...line }) => line)).toEqual([
            { who: 'you', text: 'toy to blue' },
            { who: 'claude', text: 'ok', problem: null, details: null },
            { who: 'note', text: 'Confirmed: the toy block to the blue spot, in one cycle', tone: 'dim' },
            { who: 'note', text: 'tracking, 15.1 mm from the target', tone: 'bad' },
        ]);
    });

    it('takes each outcome of confirmed moves, by its move', () => {
        const mug = { ...MOVE, object: 'mug', kind: 'mug', where: '(0.500, 0.650)' };
        const lines = chatLines(rows([
            { type: 'confirmed', text: 'confirmed: ...', moves: [MOVE, mug], at: 1 },
            result(0, 'placed', 0.0003),
            result(1, 'dropped_lift', null),
            result(2, 'placed', 0.0002), // run from the controls afterwards
        ]));
        expect(lines.map((line) => line.text)).toEqual([
            'Confirmed: the toy block to the blue spot, then the mug to (0.500, 0.650), in 2 cycles, one a move',
            'move 1: placed, 0.3 mm from the target',
            'move 2: dropped_lift',
        ]);
    });

    it('says how the service read a sentence in one line', () => {
        expect(detailsText({ model: 'claude-opus-5-5', seconds: 2.41, tries: [
            { model: 'claude-opus-5-5', stop: 'end_turn', input_tokens: 1830, output_tokens: 96 },
            { model: 'claude-opus-5-5', stop: 'end_turn', input_tokens: 1962, output_tokens: 88 },
        ] })).toBe('claude-opus-5-5 · 2.4 s · 2 requests · 3792 in / 184 out tokens');
    });

    it('reads what an older Kit (protocol 6) sends', () => {
        const older = { type: 'said', text: 'you: hello', at: 1 } as unknown as CellEvent;
        expect(chatLines(rows([older]))).toEqual([{ key: 0, who: 'you', text: 'hello' }]);
        expect(moveText({ object: 'mug', place: { spot: 'blue', xy: [0.5, 0.55] }, text: 'mug to the blue spot' } as MoveState))
            .toBe('mug to the blue spot');
    });
});
