<script lang="ts">
  import type { LayerMeta, LayerVisibility } from '../renderer/types.ts';
  import { OVERLAY_ITEMS, isLayerVisible, type OverlayKey } from '../state/visibility.ts';

  interface Props {
    layers: readonly LayerMeta[];
    visibility: LayerVisibility;
    disabled: boolean;
    onToggleLayer: (layerId: number) => void;
    onToggleOverlay: (key: OverlayKey) => void;
  }

  const { layers, visibility, disabled, onToggleLayer, onToggleOverlay }: Props = $props();
</script>

<aside class="sidebar" aria-label="Layers and Overlays">
  <section class="section" aria-labelledby="copper-layers-heading">
    <h2 id="copper-layers-heading" class="section-title">COPPER LAYERS</h2>
    {#if layers.length === 0}
      <p class="empty-hint">No copper layers</p>
    {:else}
      <ul class="toggle-list">
        {#each layers as layer, idx (layer.id)}
          <li>
            <label class="toggle-row">
              <input
                type="checkbox"
                checked={isLayerVisible(visibility, layer.id)}
                {disabled}
                onchange={() => onToggleLayer(layer.id)}
              />
              <span class="swatch" style:background={layer.color} aria-hidden="true"></span>
              <span class="label-text">
                {idx < 9 ? `${layer.name} [${idx + 1}]` : layer.name}
              </span>
            </label>
          </li>
        {/each}
      </ul>
    {/if}
  </section>

  <section class="section" aria-labelledby="overlays-heading">
    <h2 id="overlays-heading" class="section-title">OVERLAYS</h2>
    <ul class="toggle-list">
      {#each OVERLAY_ITEMS as item (item.key)}
        <li>
          <label class="toggle-row">
            <input
              type="checkbox"
              checked={visibility[item.key]}
              {disabled}
              onchange={() => onToggleOverlay(item.key)}
            />
            <span class="label-text">{item.label}</span>
          </label>
        </li>
      {/each}
    </ul>
  </section>
</aside>

<style>
  .sidebar {
    width: 220px;
    flex-shrink: 0;
    background: var(--surface);
    border-right: 1px solid var(--border);
    padding: 12px 12px 16px;
    overflow-y: auto;
    display: flex;
    flex-direction: column;
    gap: 18px;
  }

  .section {
    display: flex;
    flex-direction: column;
    gap: 6px;
  }

  .section-title {
    margin: 0;
    font-size: 11px;
    font-weight: 600;
    letter-spacing: 0.06em;
    color: var(--muted);
    user-select: none;
  }

  .empty-hint {
    margin: 4px 0 0;
    font-size: 12px;
    color: var(--muted);
  }

  .toggle-list {
    list-style: none;
    margin: 0;
    padding: 0;
    display: flex;
    flex-direction: column;
    gap: 2px;
  }

  .toggle-row {
    display: flex;
    align-items: center;
    gap: 8px;
    padding: 4px 6px;
    border-radius: 4px;
    cursor: pointer;
    user-select: none;
    color: var(--text);
    font-size: 12px;
  }

  .toggle-row:hover {
    background: rgba(255, 255, 255, 0.04);
  }

  .toggle-row input[type='checkbox'] {
    margin: 0;
    width: 14px;
    height: 14px;
    accent-color: var(--accent);
    cursor: pointer;
    flex-shrink: 0;
  }

  .toggle-row input[type='checkbox']:disabled {
    cursor: not-allowed;
    opacity: 0.45;
  }

  .swatch {
    width: 10px;
    height: 10px;
    border-radius: 2px;
    border: 1px solid rgba(255, 255, 255, 0.25);
    flex-shrink: 0;
  }

  .label-text {
    font-family: var(--mono);
    font-size: 12px;
    overflow: hidden;
    text-overflow: ellipsis;
    white-space: nowrap;
  }
</style>
