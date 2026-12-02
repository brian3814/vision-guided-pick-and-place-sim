/**
 * Targets of the operator's own, picked in the chat: `/add-target-position` (commands.ts) opens a card, each click
 * on the table in the viewport adds a target to it (named t1, t2, ... and coloured from a palette,
 * both to change), and the card's Confirm (or 確認 typed in the chat) has Kit add them as spots
 * (add_targets): from then on they are chosen and named as the three are, in every cycle.
 */
import type { ViewPoint } from '../kit/viewPoint';

/** A target on the card, before Kit adds it. `mark`: where it was clicked, in the view of `camera`. */
export interface DraftTarget {
    id: number;
    name: string;
    xy: [number, number];
    colour: string;
    mark: ViewPoint & { camera: string | null };
}

/** Colours a new target takes in turn: none of the three spots' (green, blue, red), nor the place marker's white. */
export const PALETTE = ['#f2c12e', '#2ec4c4', '#c04fd8', '#f08a24', '#e64ca0', '#7ac943', '#8d6e63'];

const CONFIRM = /^(確認|確定|好|是|ok|okay|yes|confirm)[.!。！]?$/i;
const CANCEL = /^(取消|不要|cancel|no)[.!。！]?$/i;

/** What a word typed while the card is open does to it. */
export function answer(text: string): 'confirm' | 'cancel' | null {
    const said = text.trim();
    if (CONFIRM.test(said)) return 'confirm';
    if (CANCEL.test(said)) return 'cancel';
    return null;
}

/** The first of t1, t2, ... that no spot and no target on the card has. */
export function nextName(taken: string[]): string {
    const names = new Set(taken.map((n) => n.trim().toLowerCase()));
    let n = 1;
    while (names.has(`t${n}`)) n += 1;
    return `t${n}`;
}

/** The palette's first colour not on the card yet; when all are, round again. */
export function nextColour(used: string[]): string {
    return PALETTE.find((c) => !used.includes(c)) ?? PALETTE[used.length % PALETTE.length];
}
