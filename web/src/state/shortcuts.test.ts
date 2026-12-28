import { describe, expect, it, vi } from 'vitest';
import {
  classifyShortcut,
  dispatchGlobalShortcut,
  type ShortcutKeyEventLike,
  type ShortcutTargetLike,
} from './shortcuts.ts';

function makeKeyEvent(
  key: string,
  overrides?: Partial<Omit<ShortcutKeyEventLike, 'key' | 'preventDefault'>>,
) {
  return {
    key,
    metaKey: false,
    ctrlKey: false,
    altKey: false,
    isComposing: false,
    target: null,
    preventDefault: vi.fn<() => void>(),
    ...overrides,
  };
}

describe('classifyShortcut', () => {
  it('maps F, ArrowLeft/ArrowRight, 1-9, and Escape when unguarded', () => {
    expect(classifyShortcut(makeKeyEvent('f'))).toEqual({ type: 'fit' });
    expect(classifyShortcut(makeKeyEvent('F'))).toEqual({ type: 'fit' });
    expect(classifyShortcut(makeKeyEvent('ArrowLeft'))).toEqual({
      type: 'stepTimeline',
      delta: -1,
    });
    expect(classifyShortcut(makeKeyEvent('ArrowRight'))).toEqual({
      type: 'stepTimeline',
      delta: 1,
    });
    expect(classifyShortcut(makeKeyEvent('1'))).toEqual({ type: 'toggleLayer', index: 0 });
    expect(classifyShortcut(makeKeyEvent('9'))).toEqual({ type: 'toggleLayer', index: 8 });
    expect(classifyShortcut(makeKeyEvent('0'))).toBeNull();
    expect(classifyShortcut(makeKeyEvent('Escape'))).toEqual({ type: 'dismissError' });
  });

  it('ignores all shortcuts when metaKey, ctrlKey, altKey, or isComposing is active', () => {
    expect(classifyShortcut(makeKeyEvent('f', { metaKey: true }))).toBeNull();
    expect(classifyShortcut(makeKeyEvent('1', { ctrlKey: true }))).toBeNull();
    expect(classifyShortcut(makeKeyEvent('ArrowLeft', { altKey: true }))).toBeNull();
    expect(classifyShortcut(makeKeyEvent('Escape', { isComposing: true }))).toBeNull();
  });

  it('ignores all shortcuts when focus is in text inputs, textarea, select, or contenteditable', () => {
    const blockedTargets: ShortcutTargetLike[] = [
      { tagName: 'INPUT', type: 'text' },
      { tagName: 'INPUT', type: 'search' },
      { tagName: 'INPUT', type: 'number' },
      { tagName: 'INPUT', type: '' },
      { tagName: 'TEXTAREA' },
      { tagName: 'SELECT' },
      { tagName: 'DIV', isContentEditable: true },
    ];

    for (const target of blockedTargets) {
      expect(classifyShortcut(makeKeyEvent('f', { target }))).toBeNull();
      expect(classifyShortcut(makeKeyEvent('1', { target }))).toBeNull();
      expect(classifyShortcut(makeKeyEvent('ArrowLeft', { target }))).toBeNull();
      expect(classifyShortcut(makeKeyEvent('Escape', { target }))).toBeNull();
    }
  });

  it('ignores ArrowLeft/ArrowRight when range slider has focus, while allowing other shortcuts', () => {
    const rangeTarget: ShortcutTargetLike = { tagName: 'INPUT', type: 'range' };
    expect(classifyShortcut(makeKeyEvent('ArrowLeft', { target: rangeTarget }))).toBeNull();
    expect(classifyShortcut(makeKeyEvent('ArrowRight', { target: rangeTarget }))).toBeNull();
    expect(classifyShortcut(makeKeyEvent('f', { target: rangeTarget }))).toEqual({ type: 'fit' });
    expect(classifyShortcut(makeKeyEvent('2', { target: rangeTarget }))).toEqual({
      type: 'toggleLayer',
      index: 1,
    });
  });

  it('allows all shortcuts when focus is on a checkbox or button', () => {
    const checkboxTarget: ShortcutTargetLike = { tagName: 'INPUT', type: 'checkbox' };
    expect(classifyShortcut(makeKeyEvent('1', { target: checkboxTarget }))).toEqual({
      type: 'toggleLayer',
      index: 0,
    });
    expect(classifyShortcut(makeKeyEvent('ArrowRight', { target: checkboxTarget }))).toEqual({
      type: 'stepTimeline',
      delta: 1,
    });
  });
});

describe('dispatchGlobalShortcut', () => {
  it('only invokes stepTimeline when canStepTimeline is true and dismissError when hasError is true', () => {
    const onFit = vi.fn();
    const onStepTimeline = vi.fn();
    const onToggleLayer = vi.fn();
    const onDismissError = vi.fn();

    const leftWhileRunning = makeKeyEvent('ArrowLeft');
    const handledRunning = dispatchGlobalShortcut(leftWhileRunning, {
      canStepTimeline: () => false,
      hasError: () => false,
      onFit,
      onStepTimeline,
      onToggleLayer,
      onDismissError,
    });
    expect(handledRunning).toBe(false);
    expect(onStepTimeline).not.toHaveBeenCalled();
    expect(leftWhileRunning.preventDefault).not.toHaveBeenCalled();

    const rightWhenFinished = makeKeyEvent('ArrowRight');
    const handledFinished = dispatchGlobalShortcut(rightWhenFinished, {
      canStepTimeline: () => true,
      hasError: () => true,
      onFit,
      onStepTimeline,
      onToggleLayer,
      onDismissError,
    });
    expect(handledFinished).toBe(true);
    expect(onStepTimeline).toHaveBeenCalledWith(1);
    expect(rightWhenFinished.preventDefault).toHaveBeenCalledTimes(1);

    const escNoError = makeKeyEvent('Escape');
    expect(
      dispatchGlobalShortcut(escNoError, {
        canStepTimeline: () => false,
        hasError: () => false,
        onFit,
        onStepTimeline,
        onToggleLayer,
        onDismissError,
      }),
    ).toBe(false);
    expect(onDismissError).not.toHaveBeenCalled();

    const escWithError = makeKeyEvent('Escape');
    expect(
      dispatchGlobalShortcut(escWithError, {
        canStepTimeline: () => false,
        hasError: () => true,
        onFit,
        onStepTimeline,
        onToggleLayer,
        onDismissError,
      }),
    ).toBe(true);
    expect(onDismissError).toHaveBeenCalledTimes(1);
    expect(escWithError.preventDefault).toHaveBeenCalledTimes(1);
  });
});
