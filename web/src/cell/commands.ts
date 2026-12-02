/**
 * The chat's commands: what `/` opens, as `@` opens a file list in a coding agent. Typing filters
 * the list; the arrow keys move in it, Enter runs the chosen one, Tab writes it out, Escape closes
 * it. A command is never sent to Claude.
 */

export type CommandId = 'add-targets';

export interface Command {
    id: CommandId;
    /** As typed, and as the list shows it. */
    name: string;
    /** What it does, beside its name in the list. */
    hint: string;
    /** Other ways of typing it. */
    aliases: string[];
}

export const COMMANDS: Command[] = [
    {
        id: 'add-targets', name: '/add-target-position',
        hint: 'targets of your own: click points on the table, name and colour them',
        aliases: ['/add-target-positions', '/add-targets', '/add-target', '/targets'],
    },
];

/** The commands the list shows for what is typed: all of them for '/', those it begins; none once a space is typed. */
export function matching(text: string): Command[] {
    const typed = text.trimStart().toLowerCase();
    if (!typed.startsWith('/') || /\s/.test(typed)) return [];
    return COMMANDS.filter((c) => [c.name, ...c.aliases].some((name) => name.startsWith(typed)));
}

/** The command typed out in full, or 'unknown' for another word after '/', or null for a sentence for Claude. */
export function command(text: string): CommandId | 'unknown' | null {
    const typed = text.trim().toLowerCase();
    if (!typed.startsWith('/')) return null;
    return COMMANDS.find((c) => c.name === typed || c.aliases.includes(typed))?.id ?? 'unknown';
}
