export interface ShortcutTargetLike {
  readonly tagName?: string;
  readonly type?: string;
  readonly isContentEditable?: boolean;
}

export interface ShortcutKeyEventLike {
  readonly key: string;
  readonly metaKey: boolean;
  readonly ctrlKey: boolean;
  readonly altKey: boolean;
  readonly isComposing: boolean;
  readonly target: EventTarget | ShortcutTargetLike | null;
  preventDefault(): void;
}

export type ShortcutAction =
  | { readonly type: 'fit' }
  | { readonly type: 'stepTimeline'; readonly delta: -1 | 1 }
  | { readonly type: 'toggleLayer'; readonly index: number }
  | { readonly type: 'dismissError' };

export interface GlobalShortcutHandlers {
  canStepTimeline: () => boolean;
  hasError: () => boolean;
  onFit: () => void;
  onStepTimeline: (delta: -1 | 1) => void;
  onToggleLayer: (index: number) => void;
  onDismissError: () => void;
}

const NON_TEXT_INPUT_TYPES = new Set([
  'checkbox',
  'radio',
  'range',
  'button',
  'submit',
  'reset',
  'color',
  'file',
  'hidden',
  'image',
]);

function asShortcutTarget(
  target: EventTarget | ShortcutTargetLike | null,
): ShortcutTargetLike | null {
  if (!target || typeof target !== 'object') return null;
  return target as ShortcutTargetLike;
}

function isTextEditableTarget(rawTarget: EventTarget | ShortcutTargetLike | null): boolean {
  const target = asShortcutTarget(rawTarget);
  if (!target) return false;
  if (target.isContentEditable === true) return true;
  const tag = target.tagName?.toUpperCase();
  if (tag === 'TEXTAREA' || tag === 'SELECT') {
    return true;
  }
  if (tag === 'INPUT') {
    const inputType = (target.type ?? '').toLowerCase();
    return !NON_TEXT_INPUT_TYPES.has(inputType);
  }
  return false;
}

function isRangeInputTarget(rawTarget: EventTarget | ShortcutTargetLike | null): boolean {
  const target = asShortcutTarget(rawTarget);
  if (!target) return false;
  return target.tagName?.toUpperCase() === 'INPUT' && (target.type ?? '').toLowerCase() === 'range';
}

/**
 * Pure modifier- and focus-guarded global keyboard shortcut classifier.
 *
 * - Ignores all shortcuts when `metaKey || ctrlKey || altKey || isComposing`.
 * - Ignores all shortcuts when focus is in text inputs, `<textarea>`, `<select>`, or
 *   `[contenteditable]`.
 * - Ignores `ArrowLeft`/`ArrowRight` when `<input type="range">` has focus so native slider
 *   stepping is preserved.
 */
export function classifyShortcut(event: ShortcutKeyEventLike): ShortcutAction | null {
  if (event.metaKey || event.ctrlKey || event.altKey || event.isComposing) {
    return null;
  }
  if (isTextEditableTarget(event.target)) {
    return null;
  }

  switch (event.key) {
    case 'f':
    case 'F':
      return { type: 'fit' };
    case 'ArrowLeft':
      return isRangeInputTarget(event.target) ? null : { type: 'stepTimeline', delta: -1 };
    case 'ArrowRight':
      return isRangeInputTarget(event.target) ? null : { type: 'stepTimeline', delta: 1 };
    case 'Escape':
      return { type: 'dismissError' };
    default:
      if (event.key.length === 1 && event.key >= '1' && event.key <= '9') {
        return { type: 'toggleLayer', index: Number(event.key) - 1 };
      }
      return null;
  }
}

/**
 * Classify and dispatch a global `keydown` event, calling `preventDefault()` only when handled.
 */
export function dispatchGlobalShortcut(
  event: ShortcutKeyEventLike,
  handlers: GlobalShortcutHandlers,
): boolean {
  const action = classifyShortcut(event);
  if (!action) return false;

  switch (action.type) {
    case 'fit':
      event.preventDefault();
      handlers.onFit();
      return true;
    case 'stepTimeline':
      if (!handlers.canStepTimeline()) return false;
      event.preventDefault();
      handlers.onStepTimeline(action.delta);
      return true;
    case 'toggleLayer':
      event.preventDefault();
      handlers.onToggleLayer(action.index);
      return true;
    case 'dismissError':
      if (!handlers.hasError()) return false;
      event.preventDefault();
      handlers.onDismissError();
      return true;
  }
}
