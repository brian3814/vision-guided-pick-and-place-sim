/**
 * Kit's grid on the table's plane, drawn or not, as Isaac Sim's Show By Type > Grid: under the camera
 * menu. Off at first with --web: the stream shows the grid only in the frames Kit draws while the
 * simulation waits for a plan, so it comes and goes. It can be turned at any time, even while
 * cycles run.
 */
import { useState } from 'react';
import type { Kit } from './useKit';

export function GridToggle({ kit, on }: { kit: Kit; on: boolean }) {
    const [problem, setProblem] = useState('');
    const turn = (to: boolean) => {
        setProblem('');
        kit.request('grid', { on: to })
            .then((answer) => {
                if (!answer.ok) setProblem(answer.error ?? 'Kit could not turn the grid');
            })
            .catch((error: Error) => setProblem(error.message));
    };
    return (
        <>
            <label className="grid-toggle" title="Kit's grid on the table's plane (in the stream it may come and go while Kit waits for a plan)">
                <input type="checkbox" checked={on} disabled={kit.status !== 'live'} onChange={(e) => turn(e.target.checked)} />
                Grid
            </label>
            {problem && <p className="bad">{problem}</p>}
        </>
    );
}
