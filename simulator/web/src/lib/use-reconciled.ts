import { useCallback, useEffect, useState } from "react";

interface Pending<T> {
  value: T;
  at: number;
}

/**
 * Optimistic value that reconciles with the stream. `set` shows the requested
 * value at once; as soon as the stream agrees, or after `holdMs` if it never
 * does, the value from the stream wins again.
 */
export function useReconciled<T>(actual: T | undefined, holdMs = 1500): [T | undefined, (value: T) => void] {
  const [pending, setPending] = useState<Pending<T> | null>(null);

  useEffect(() => {
    if (!pending) return;
    if (pending.value === actual) {
      setPending(null);
      return;
    }
    const left = holdMs - (performance.now() - pending.at);
    const timer = setTimeout(() => setPending(null), Math.max(0, left));
    return () => clearTimeout(timer);
  }, [pending, actual, holdMs]);

  const set = useCallback((value: T) => setPending({ value, at: performance.now() }), []);
  return [pending ? pending.value : actual, set];
}
