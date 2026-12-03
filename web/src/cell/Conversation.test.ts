/**
 * The Conversation tab drawn from what Kit's bridge really sends (contract.json), without a browser:
 * the scene card above, the chat below, with a proposed move to confirm and Claude reading.
 */
import { createElement } from 'react';
import { renderToStaticMarkup } from 'react-dom/server';
import { describe, expect, it } from 'vitest';
import type { CellEvent, CellState, ConversationState } from '../kit/protocol';
import contract from './contract.json';
import { Conversation } from './Conversation';

type Message = { event_type: string; payload: { state?: CellState; event?: CellEvent } };
const received = (contract as unknown as { receive?: Message }[]).flatMap((step) => (step.receive ? [step.receive] : []));
const states = received.flatMap((m) => (m.event_type === 'cell:state' ? [m.payload.state!] : []));
const rows = received.flatMap((m) => (m.event_type === 'cell:event' ? [m.payload.event!] : [])).map((event, key) => ({ key, event }));

function draw(conversation: ConversationState, free = true, running: CellState | null = null): string {
    const nothing = () => {};
    return renderToStaticMarkup(createElement(Conversation, {
        conversation, rows, live: true, free, active: true, camera: null, spots: ['green', 'blue', 'red'],
        onSay: nothing, onConfirm: nothing, onDismiss: nothing, running: running !== null, stopping: false, onStop: nothing,
        policy: running?.policy ?? null, ask: () => Promise.resolve({ ok: true }),
    }));
}

describe('the Conversation tab', () => {
    it('shows a policy at work as it goes, and folds what it did under the result of its move', () => {
        const live = states.find((s) => s.policy !== null)!;
        const html = draw(live.conversation!, false, live);
        expect(html).toContain('class="policy-card"');
        for (const text of ['replay:results/episodes/demos drives the arm', '“pick up the valve and put it on the red spot”',
            'request 1 · 101 ms (mean 100) · 10 actions', 'gripper open · tool at (0.80, -0.25, 0.30)', '1.0 of at most 40 s']) {
            expect(html).toContain(text);
        }
        const after = draw(states.at(-1)!.conversation!);
        expect(after).not.toContain('class="policy-card"');
        expect(after).toContain('class="llm-details policy-details"');
        for (const text of ['replay:results/episodes/demos · 6 requests · 104 ms mean, 106 ms most · done after 6.2 s',
            'asked every 0.1 s · closed at 3.0 s, opened at 5.5 s', '<li>0.0 s · 101 ms · 10 actions</li>']) {
            expect(after).toContain(text);
        }
    });

    it('shows the scene card above the chat', () => {
        const html = draw(states.at(-1)!.conversation!);
        expect(html.indexOf('scene-card')).toBeLessThan(html.indexOf('class="chat"'));
        for (const text of ['sent with each sentence', 'RG2 · valve · the t2 spot', 'green (0.75, 0.35)', 'x -0.27 to 1.17 m',
            'where the last move left it, on the t2 spot', 'a move can go on from here',
            'forward from the arm']) {
            expect(html).toContain(text);
        }
    });

    it('draws what was said to the right and Claude to the left, with how the confirmed move went', () => {
        const html = draw(states.at(-1)!.conversation!);
        expect(html).toContain('<div class="bubble you">put the valve on the red marker</div>');
        expect(html).toContain('<div class="bubble claude">I&#x27;ll put the valve on the red spot.<details');
        expect(html).toContain('<p class="chat-note good">placed, 4.2 mm from the target</p>');
        expect(html).toContain('<span class="why">the instruction service did not answer');
    });

    it('folds how Claude read a sentence under its reply: each request, and the move it sent back', () => {
        const html = draw(states.at(-1)!.conversation!);
        expect(html).toContain('<details class="llm-details"><summary>details</summary>');
        expect(html).toContain('claude-opus-5-5 · 2.4 s · 2 requests · 3792 in / 184 out tokens');
        expect(html).toContain('sent back: there is no spot &#x27;purple&#x27;');
    });

    it('shows a proposed move as a card to confirm, and Claude reading', () => {
        const proposing = states.find((s) => s.conversation?.proposal)!.conversation!;
        expect(draw(proposing)).toContain('the valve to the red spot, in one cycle');
        expect(draw(proposing)).toMatch(/<button type="button">Confirm<\/button>/);
        expect(draw(proposing, false)).toMatch(/<button type="button" disabled="">Confirm<\/button>/);
        const planning = [...states].reverse().find((s) => s.conversation?.proposal)!.conversation!;
        expect(draw(planning)).toContain('Proposed plan, in 2 cycles, one a move');
        expect(draw(planning)).toContain('<ol class="plan" title="toy to the blue spot, then valve to the t2 spot"><li>the toy to the blue spot</li>');
        const reading = states.find((s) => s.conversation?.waiting)!.conversation!;
        expect(draw(reading)).toContain('Claude is reading it');
        expect(draw(reading)).toMatch(/<input type="text" disabled=""/);
    });
});
