/**
 * Where a click on the streamed video falls in Kit's view. The video draws Kit's picture whole and as
 * large as it fits (object-fit: contain), so bars may be left beside it, or above and below it.
 */

/** A point of Kit's view, from its left and top, as shares of its width and height (0 to 1). */
export type ViewPoint = { u: number; v: number };

interface Box {
    left: number;
    top: number;
    width: number;
    height: number;
}

/**
 * The click at (x, y) in the page, on a video element at `box` (its client rect) drawing a picture
 * `picture.width` x `picture.height` pixels: where it falls in the picture; null on the bars, or
 * before the video has a picture.
 */
/**
 * Where a point of Kit's view is drawn on a video `width` x `height` (its client size), from its left
 * and top: as viewPoint, the other way round. Null before the video has a picture.
 */
export function pointAt(point: ViewPoint, box: { width: number; height: number }, picture: { width: number; height: number }):
    { x: number; y: number } | null {
    if (picture.width <= 0 || picture.height <= 0 || box.width <= 0 || box.height <= 0) return null;
    const scale = Math.min(box.width / picture.width, box.height / picture.height);
    const [width, height] = [picture.width * scale, picture.height * scale];
    return { x: (box.width - width) / 2 + point.u * width, y: (box.height - height) / 2 + point.v * height };
}

export function viewPoint(x: number, y: number, box: Box, picture: { width: number; height: number }): ViewPoint | null {
    if (picture.width <= 0 || picture.height <= 0 || box.width <= 0 || box.height <= 0) return null;
    const scale = Math.min(box.width / picture.width, box.height / picture.height);
    const [width, height] = [picture.width * scale, picture.height * scale];
    const u = (x - box.left - (box.width - width) / 2) / width;
    const v = (y - box.top - (box.height - height) / 2) / height;
    return u >= 0 && u <= 1 && v >= 0 && v <= 1 ? { u, v } : null;
}
