export type Notation = 'fixed' | 'scientific';
export function formatNumber(
  value: number | undefined,
  precision = 3,
  notation: Notation = 'fixed',
): string {
  if (value === undefined || !Number.isFinite(value)) return '—';
  if (notation === 'scientific') return value.toExponential(precision);
  // toFixed itself switches to exponential notation at 1e21.
  const fixed = Math.abs(value) >= 1e21
    ? value.toLocaleString('en-US', {
        useGrouping: false,
        minimumFractionDigits: precision,
        maximumFractionDigits: precision,
      })
    : value.toFixed(precision);
  return Number(fixed) === 0 && fixed.startsWith('-') ? fixed.slice(1) : fixed;
}
