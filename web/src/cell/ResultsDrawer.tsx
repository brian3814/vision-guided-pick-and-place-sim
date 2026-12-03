/**
 * The results so far, as a bar at the panel's bottom edge: closed, one line, how many cycles and the
 * latest result; open, it grows upward into the list, as tall as its handle is dragged (or moved
 * with the arrow keys). Open or closed, and how tall, are kept in this browser for the next visit.
 */
import { useEffect, useRef, useState } from 'react';
import type { KeyboardEvent, PointerEvent } from 'react';
import { details, isLog, look } from './results';
import type { Results, Row } from './results';

const KEPT = 'pick-place.results-drawer';
const DEFAULT_PX = 240;
const LEAST_PX = 100;
const LEFT_ABOVE_PX = 140; // of the panel, for what is above when the list is as tall as it goes
const STEP_PX = 20;
const LEGEND = 'start pose (lies: where the last move left the object): outcome, place error; with the camera: how far off the found pose was';

interface Kept {
    open: boolean;
    height: number;
}

/** What was kept; the defaults when the browser keeps nothing (a private window, storage turned off). */
function kept(): Kept {
    try {
        const value = JSON.parse(localStorage.getItem(KEPT) ?? '{}');
        return { open: value.open === true, height: Number(value.height) || DEFAULT_PX };
    } catch {
        return { open: false, height: DEFAULT_PX };
    }
}

function keep(value: Kept): void {
    try {
        localStorage.setItem(KEPT, JSON.stringify(value));
    } catch {
        // Not kept: the next visit starts closed, at the default height.
    }
}

export function ResultsDrawer({ results }: { results: Results }) {
    const [{ open, height }, set] = useState<Kept>(kept);
    useEffect(() => keep({ open, height }), [open, height]);
    const drawer = useRef<HTMLElement>(null);
    const drag = useRef<{ y: number; height: number } | null>(null);

    const rows = results.rows.filter((row) => isLog(row.event));
    const cycles = rows.filter((row) => row.event.type === 'result');
    const last = cycles.at(-1);

    /** A height the panel has room for. */
    const fit = (px: number) => {
        const panel = drawer.current?.parentElement?.clientHeight ?? Infinity;
        return Math.round(Math.max(LEAST_PX, Math.min(px, panel - LEFT_ABOVE_PX)));
    };
    const grab = (event: PointerEvent<HTMLDivElement>) => {
        event.currentTarget.setPointerCapture(event.pointerId);
        drag.current = { y: event.clientY, height };
    };
    const move = (event: PointerEvent<HTMLDivElement>) => {
        if (drag.current) set({ open, height: fit(drag.current.height + drag.current.y - event.clientY) });
    };
    const drop = () => {
        drag.current = null;
    };
    const nudge = (event: KeyboardEvent<HTMLDivElement>) => {
        const by = { ArrowUp: STEP_PX, ArrowDown: -STEP_PX }[event.key];
        if (by === undefined) return;
        event.preventDefault();
        set({ open, height: fit(height + by) });
    };

    return (
        <section ref={drawer} className={open ? 'drawer open' : 'drawer'} style={open ? { height } : undefined} aria-label="Results">
            {open && (
                <div className="drawer-handle" role="separator" aria-orientation="horizontal" aria-label="Height of the results"
                     aria-valuenow={height} tabIndex={0} title="Drag to make the results taller or shorter (or the arrow keys)"
                     onPointerDown={grab} onPointerMove={move} onPointerUp={drop} onPointerCancel={drop} onKeyDown={nudge} />
            )}
            <button type="button" className="drawer-bar" aria-expanded={open} title={`Results (${LEGEND})`}
                    onClick={() => set({ open: !open, height })}>
                <span className="chevron" aria-hidden="true">{open ? '▾' : '▴'}</span>
                <span>Results</span>
                <span className="dim">{cycles.length} {cycles.length === 1 ? 'cycle' : 'cycles'}</span>
                {!open && last && <span className={`last ${look(last.event)}`}>{last.event.text.trim()}</span>}
            </button>
            {open && <ResultsList rows={rows} next={results.next} />}
        </section>
    );
}

function ResultsList({ rows, next }: { rows: Row[]; next: number }) {
    const box = useRef<HTMLDivElement>(null);
    useEffect(() => {
        // Show the newest line, as a log does.
        if (box.current) box.current.scrollTop = box.current.scrollHeight;
    }, [next]);
    return (
        <div className="results" ref={box}>
            <p className="results-legend">{LEGEND}</p>
            {rows.map(({ key, event }) => (
                <div key={key} className={`row ${look(event)}`} title={details(event)}>
                    {event.text}
                </div>
            ))}
        </div>
    );
}
