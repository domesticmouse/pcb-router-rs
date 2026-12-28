<script lang="ts">
  interface Props {
    message: string | null;
    onDismiss: () => void;
  }

  const { message, onDismiss }: Props = $props();
</script>

{#if message !== null}
  <div class="error-banner" role="alert">
    <span class="error-text">{message}</span>
    <button type="button" class="btn-dismiss" onclick={onDismiss}>Dismiss</button>
  </div>
{/if}

<style>
  .error-banner {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    padding: 8px 14px;
    background: var(--error-bg);
    border-bottom: 1px solid var(--error-border);
    color: var(--status-error);
    font-size: 12px;
    flex-shrink: 0;
  }

  .error-text {
    font-family: var(--mono);
    overflow-wrap: anywhere;
  }

  .btn-dismiss {
    padding: 3px 8px;
    border-radius: 4px;
    border: 1px solid var(--error-border);
    background: transparent;
    color: var(--text);
    font-size: 12px;
    cursor: pointer;
    flex-shrink: 0;
  }

  .btn-dismiss:hover {
    background: rgba(248, 113, 113, 0.2);
  }
</style>
