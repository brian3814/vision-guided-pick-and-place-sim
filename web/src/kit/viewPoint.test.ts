import { describe, expect, it } from 'vitest';
import { viewPoint } from './viewPoint';

const PICTURE = { width: 1280, height: 720 };

describe('where a click falls in Kit\'s view', () => {
    it('is the share of the picture across and down, where the picture fills the video', () => {
        const box = { left: 100, top: 50, width: 640, height: 360 };
        expect(viewPoint(420, 230, box, PICTURE)).toEqual({ u: 0.5, v: 0.5 });
        expect(viewPoint(100, 50, box, PICTURE)).toEqual({ u: 0, v: 0 });
        expect(viewPoint(740, 410, box, PICTURE)).toEqual({ u: 1, v: 1 });
        expect(viewPoint(260, 320, box, PICTURE)).toEqual({ u: 0.25, v: 0.75 });
    });

    it('leaves out the bars beside a picture in a wider video', () => {
        const box = { left: 0, top: 0, width: 1000, height: 360 }; // the picture is 640 wide, from 180
        expect(viewPoint(180, 0, box, PICTURE)).toEqual({ u: 0, v: 0 });
        expect(viewPoint(500, 180, box, PICTURE)).toEqual({ u: 0.5, v: 0.5 });
        expect(viewPoint(179, 180, box, PICTURE)).toBeNull();
        expect(viewPoint(821, 180, box, PICTURE)).toBeNull();
    });

    it('leaves out the bars above and below a picture in a taller video', () => {
        const box = { left: 0, top: 0, width: 640, height: 600 }; // the picture is 360 high, from 120
        expect(viewPoint(320, 120, box, PICTURE)).toEqual({ u: 0.5, v: 0 });
        expect(viewPoint(320, 480, box, PICTURE)).toEqual({ u: 0.5, v: 1 });
        expect(viewPoint(320, 100, box, PICTURE)).toBeNull();
        expect(viewPoint(320, 500, box, PICTURE)).toBeNull();
    });

    it('is nowhere before the video has a picture', () => {
        expect(viewPoint(10, 10, { left: 0, top: 0, width: 640, height: 360 }, { width: 0, height: 0 })).toBeNull();
    });
});
