import { describe, expect, it } from 'vitest';
import { formatNumber } from '../src/core/format';

describe('numeric display formatting', () => {
  it('keeps fixed decimal places as values approach and cross zero', () => {
    expect([0.001, 0.000001, 0.0000001, 0, -0.0000001].map((v) => formatNumber(v)))
      .toEqual(['0.001', '0.000', '0.000', '0.000', '0.000']);
    expect(formatNumber(0.0000001, 8)).toBe('0.00000010');
    expect(formatNumber(1e21, 3)).toBe('1000000000000000000000.000');
  });

  it('uses scientific notation when selected and preserves unavailable values', () => {
    expect(formatNumber(1e-7, 3, 'scientific')).toBe('1.000e-7');
    expect(formatNumber(undefined)).toBe('—');
    expect(formatNumber(NaN)).toBe('—');
    expect(formatNumber(Infinity)).toBe('—');
  });
});
