/**
 * A layer over the viewport that takes clicks for the page instead of Kit, so a click does not
 * orbit or select in Kit: where it falls in Kit's view. A click on the bars beside the picture is
 * nothing; Escape lets the layer go. The camera menu stays over it, so the camera can still be changed.
 * `marks`: points already taken, drawn where they were clicked (labelled dots), while more are picked.
 */
import { useEffect } from 'react';
import type { PointerEvent } from 'react';
import { createPortal } from 'react-dom';
import { VIDEO_ID, VIEWPORT_ID } from './Viewport';
import { pointAt, viewPoint } from './viewPoint';
import type { ViewPoint } from './viewPoint';

export interface Mark extends ViewPoint {
    colour: string;
    label: string;
}

interface Props {
    /** What the layer says while it waits for a click. */
    hint: string;
    onPoint: (point: ViewPoint) => void;
    onCancel: () => void;
    marks?: Mark[];
}

export function PickLayer({ hint, onPoint, onCancel, marks = [] }: Props) {
    useEffect(() => {
        const key = (event: KeyboardEvent) => {
            if (event.key === 'Escape') onCancel();
        };
        window.addEventListener('keydown', key);
        return () => window.removeEventListener('keydown', key);
    }, [onCancel]);

    const viewport = document.getElementById(VIEWPORT_ID);
    if (!viewport) return null;
    const video = document.getElementById(VIDEO_ID) as HTMLVideoElement | null;
    const picture = { width: video?.videoWidth ?? 0, height: video?.videoHeight ?? 0 };

    const press = (event: PointerEvent<HTMLDivElement>) => {
        event.preventDefault(); // no mouse events after it, for Kit or the page
        if (event.button !== 0 || !video) return;
        const point = viewPoint(event.clientX, event.clientY, video.getBoundingClientRect(), picture);
        if (point) onPoint(point);
    };
    const box = video?.getBoundingClientRect() ?? { width: 0, height: 0 };

    return createPortal(
        <div className="pick-layer" onPointerDown={press} onContextMenu={(event) => event.preventDefault()}>
            {marks.map((mark) => {
                const at = pointAt(mark, box, picture);
                return at && (
                    <span key={mark.label} className="pick-mark" style={{ left: at.x, top: at.y, background: mark.colour }}>
                        <span className="pick-mark-label">{mark.label}</span>
                    </span>
                );
            })}
            <p>{hint}</p>
        </div>,
        viewport,
    );
}
