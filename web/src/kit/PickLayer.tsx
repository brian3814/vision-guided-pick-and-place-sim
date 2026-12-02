/**
 * A layer over the viewport that takes one click for the page instead of Kit, so the click does not
 * orbit or select in Kit: where it falls in Kit's view. A click on the bars beside the picture is
 * nothing; Escape lets the layer go. The camera menu stays over it, so the camera can still be changed.
 */
import { useEffect } from 'react';
import type { PointerEvent } from 'react';
import { createPortal } from 'react-dom';
import { VIDEO_ID, VIEWPORT_ID } from './Viewport';
import { viewPoint } from './viewPoint';
import type { ViewPoint } from './viewPoint';

interface Props {
    /** What the layer says while it waits for the click. */
    hint: string;
    onPoint: (point: ViewPoint) => void;
    onCancel: () => void;
}

export function PickLayer({ hint, onPoint, onCancel }: Props) {
    useEffect(() => {
        const key = (event: KeyboardEvent) => {
            if (event.key === 'Escape') onCancel();
        };
        window.addEventListener('keydown', key);
        return () => window.removeEventListener('keydown', key);
    }, [onCancel]);

    const viewport = document.getElementById(VIEWPORT_ID);
    if (!viewport) return null;

    const press = (event: PointerEvent<HTMLDivElement>) => {
        event.preventDefault(); // no mouse events after it, for Kit or the page
        if (event.button !== 0) return;
        const video = document.getElementById(VIDEO_ID) as HTMLVideoElement | null;
        if (!video) return;
        const point = viewPoint(event.clientX, event.clientY, video.getBoundingClientRect(),
                                { width: video.videoWidth, height: video.videoHeight });
        if (point) onPoint(point);
    };

    return createPortal(
        <div className="pick-layer" onPointerDown={press} onContextMenu={(event) => event.preventDefault()}>
            <p>{hint}</p>
        </div>,
        viewport,
    );
}
