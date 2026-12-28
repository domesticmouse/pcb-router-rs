import { describe, expect, it, vi } from 'vitest';
import type { FixtureIndexEntry } from '../worker/protocol.ts';
import {
  buildViewerQuery,
  parseModeParam,
  resolveInitialQuery,
  syncViewerUrl,
  type HistoryWindowLike,
} from './query.ts';

const SAMPLE_ENTRIES: readonly FixtureIndexEntry[] = [
  { id: 'combined_unit', hasPro: true },
  { id: 'drum_sequencer_riser', hasPro: false },
  { id: 'kick_drum', hasPro: true },
  { id: 'sample_breakout', hasPro: false },
];

describe('parseModeParam', () => {
  it('accepts canonical modes and pcb-bench aliases case-insensitively', () => {
    expect(parseModeParam('reference')).toBe('reference');
    expect(parseModeParam('kicad-reference')).toBe('reference');
    expect(parseModeParam('KiCad-Reference')).toBe('reference');

    expect(parseModeParam('grid')).toBe('grid');
    expect(parseModeParam('grid-pathfinder')).toBe('grid');
    expect(parseModeParam('  GRID-PathFinder  ')).toBe('grid');

    expect(parseModeParam('shape')).toBe('shape');
    expect(parseModeParam('shape-pathfinder')).toBe('shape');
    expect(parseModeParam('Shape-Pathfinder')).toBe('shape');
  });

  it('defaults missing, empty, or unknown values to reference', () => {
    expect(parseModeParam(null)).toBe('reference');
    expect(parseModeParam('')).toBe('reference');
    expect(parseModeParam('   ')).toBe('reference');
    expect(parseModeParam('unknown')).toBe('reference');
    expect(parseModeParam('topo-router')).toBe('reference');
  });
});

describe('resolveInitialQuery', () => {
  it('defaults to kick_drum and reference mode when query is empty', () => {
    const resolved = resolveInitialQuery('', SAMPLE_ENTRIES);
    expect(resolved).toEqual({
      fixture: { id: 'kick_drum', hasPro: true },
      mode: 'reference',
      notice: null,
    });
  });

  it('falls back to the first alphabetical fixture when kick_drum is absent', () => {
    const unsorted: readonly FixtureIndexEntry[] = [
      { id: 'sample_breakout', hasPro: false },
      { id: 'alpha_board', hasPro: true },
      { id: 'drum_sequencer_riser', hasPro: false },
    ];
    const resolved = resolveInitialQuery('', unsorted);
    expect(resolved).toEqual({
      fixture: { id: 'alpha_board', hasPro: true },
      mode: 'reference',
      notice: null,
    });
  });

  it('resolves allowlisted fixture and aliased routed mode without a notice', () => {
    const resolved = resolveInitialQuery(
      '?fixture=drum_sequencer_riser&mode=shape-pathfinder',
      SAMPLE_ENTRIES,
    );
    expect(resolved).toEqual({
      fixture: { id: 'drum_sequencer_riser', hasPro: false },
      mode: 'shape',
      notice: null,
    });
  });

  it('treats empty fixture parameter as missing without a notice', () => {
    const resolved = resolveInitialQuery('?fixture=&mode=grid', SAMPLE_ENTRIES);
    expect(resolved).toEqual({
      fixture: { id: 'kick_drum', hasPro: true },
      mode: 'grid',
      notice: null,
    });
  });

  it('rejects unknown or hostile fixture values, falls back to kick_drum, and emits a notice', () => {
    const unknown = resolveInitialQuery(
      '?fixture=nonexistent&mode=grid-pathfinder',
      SAMPLE_ENTRIES,
    );
    expect(unknown.fixture).toEqual({ id: 'kick_drum', hasPro: true });
    expect(unknown.mode).toBe('grid');
    expect(unknown.notice).toContain('nonexistent');
    expect(unknown.notice).toContain('kick_drum');

    const traversal = resolveInitialQuery('?fixture=../../secret', SAMPLE_ENTRIES);
    expect(traversal.fixture).toEqual({ id: 'kick_drum', hasPro: true });
    expect(traversal.mode).toBe('reference');
    expect(traversal.notice).toContain('../../secret');

    const xss = resolveInitialQuery('?fixture=%3Cscript%3Ealert(1)%3C%2Fscript%3E', SAMPLE_ENTRIES);
    expect(xss.fixture).toEqual({ id: 'kick_drum', hasPro: true });
    expect(xss.notice).toContain('<script>alert(1)</script>');
  });

  it('returns null fixture when the fixture index is empty', () => {
    expect(resolveInitialQuery('?fixture=kick_drum&mode=grid', [])).toEqual({
      fixture: null,
      mode: 'grid',
      notice: null,
    });
  });
});

describe('buildViewerQuery', () => {
  it('omits default mode=reference and includes routed modes', () => {
    expect(buildViewerQuery('kick_drum', 'reference')).toBe('?fixture=kick_drum');
    expect(buildViewerQuery('kick_drum', 'grid')).toBe('?fixture=kick_drum&mode=grid');
    expect(buildViewerQuery('drum_sequencer_riser', 'shape')).toBe(
      '?fixture=drum_sequencer_riser&mode=shape',
    );
  });

  it('percent-encodes fixture IDs', () => {
    expect(buildViewerQuery('board name&1', 'grid')).toBe('?fixture=board%20name%261&mode=grid');
  });
});

describe('syncViewerUrl', () => {
  it('calls history.replaceState preserving pathname and hash when query changes', () => {
    const replaceState = vi.fn();
    const mockWin: HistoryWindowLike = {
      location: {
        pathname: '/pcb-router-rs/viewer/',
        search: '?fixture=kick_drum',
        hash: '#section',
      },
      history: { replaceState },
    };

    syncViewerUrl('drum_sequencer_riser', 'shape', mockWin);
    expect(replaceState).toHaveBeenCalledTimes(1);
    expect(replaceState).toHaveBeenCalledWith(
      null,
      '',
      '/pcb-router-rs/viewer/?fixture=drum_sequencer_riser&mode=shape#section',
    );
  });

  it('omits mode=reference and skips replaceState when search is already synchronized', () => {
    const replaceState = vi.fn();
    const mockWin: HistoryWindowLike = {
      location: {
        pathname: '/viewer/',
        search: '?fixture=kick_drum',
        hash: '',
      },
      history: { replaceState },
    };

    syncViewerUrl('kick_drum', 'reference', mockWin);
    expect(replaceState).not.toHaveBeenCalled();
  });
});
