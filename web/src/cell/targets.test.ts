import { describe, expect, it } from 'vitest';
import { pointAt, viewPoint } from '../kit/viewPoint';
import { COMMANDS, command, matching } from './commands';
import { PALETTE, answer, nextColour, nextName } from './targets';

describe('targets picked in the chat', () => {
    it('opens on /add-target-position, and knows no other command', () => {
        expect(command('/add-target-position')).toBe('add-targets');
        expect(command('  /Add-Target-Positions ')).toBe('add-targets');
        expect(command('/targets')).toBe('add-targets');
        expect(command('/fly')).toBe('unknown');
        expect(command('put the mug on the blue spot')).toBeNull();
    });

    it('lists the commands for what is typed after /, as an @ lists files', () => {
        expect(matching('/')).toEqual(COMMANDS);
        expect(matching('/add').map((c) => c.name)).toEqual(['/add-target-position']);
        expect(matching('/tar').map((c) => c.name)).toEqual(['/add-target-position']); // by an alias
        expect(matching('/fly')).toEqual([]);
        expect(matching('/add ')).toEqual([]); // a space: no more a command being typed
        expect(matching('put / here')).toEqual([]);
    });

    it('is confirmed or cancelled by a word, in Chinese or English', () => {
        for (const yes of ['確認', '確定。', 'OK', 'confirm', 'yes!']) expect(answer(yes)).toBe('confirm');
        for (const no of ['取消', 'cancel', 'No']) expect(answer(no)).toBe('cancel');
        expect(answer('確認一下顏色')).toBeNull();
    });

    it('names a new target t1, t2, ... past the names taken', () => {
        expect(nextName(['green', 'blue', 'red'])).toBe('t1');
        expect(nextName(['green', 'T1', 't2', 't4'])).toBe('t3');
    });

    it('colours a new target from the palette, one not on the card yet', () => {
        expect(nextColour([])).toBe(PALETTE[0]);
        expect(nextColour([PALETTE[0], PALETTE[2]])).toBe(PALETTE[1]);
        expect(nextColour([...PALETTE])).toBe(PALETTE[0]);
    });

    it('marks a clicked point where it was clicked, bars beside the picture and all', () => {
        const box = { left: 0, top: 0, width: 1000, height: 360 };
        const picture = { width: 1280, height: 720 };
        const point = viewPoint(500, 90, box, picture)!;
        expect(pointAt(point, box, picture)).toEqual({ x: 500, y: 90 });
        expect(pointAt({ u: 0, v: 1 }, box, picture)).toEqual({ x: 180, y: 360 });
        expect(pointAt(point, box, { width: 0, height: 0 })).toBeNull();
    });
});
