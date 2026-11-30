// Light/dark theme. The choice lives in localStorage; with no saved choice
// the system setting decides and is followed live. The theme is applied as
// data-theme on <html>, which is the only switch the CSS tokens key off.

import { useCallback, useEffect, useState, useSyncExternalStore } from "react";

export type Theme = "light" | "dark";
const KEY = "shamrock-theme";

function saved(): Theme | null {
  try {
    const value = localStorage.getItem(KEY);
    return value === "light" || value === "dark" ? value : null;
  } catch {
    return null;
  }
}

const systemQuery = () => window.matchMedia("(prefers-color-scheme: dark)");

function apply(theme: Theme): void {
  document.documentElement.setAttribute("data-theme", theme);
}

export function useTheme(): [Theme, (theme: Theme) => void] {
  const [theme, setThemeState] = useState<Theme>(() => saved() ?? (systemQuery().matches ? "dark" : "light"));

  useEffect(() => apply(theme), [theme]);

  useEffect(() => {
    const query = systemQuery();
    const onChange = () => {
      if (!saved()) setThemeState(query.matches ? "dark" : "light");
    };
    query.addEventListener("change", onChange);
    return () => query.removeEventListener("change", onChange);
  }, []);

  const setTheme = useCallback((next: Theme) => {
    try {
      localStorage.setItem(KEY, next);
    } catch {
      // Storage can be unavailable (private mode); the choice still applies for this visit.
    }
    setThemeState(next);
  }, []);

  return [theme, setTheme];
}

/** Read a CSS custom property from <html>, e.g. cssVar("--gold-b"). */
export function cssVar(name: string): string {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

/** Run `callback` whenever data-theme on <html> changes. Returns a cleanup. */
export function onThemeChange(callback: () => void): () => void {
  const observer = new MutationObserver(callback);
  observer.observe(document.documentElement, { attributes: true, attributeFilter: ["data-theme"] });
  return () => observer.disconnect();
}

const motionQuery = () => window.matchMedia("(prefers-reduced-motion: reduce)");

export function prefersReducedMotion(): boolean {
  return motionQuery().matches;
}

export function useReducedMotion(): boolean {
  return useSyncExternalStore(
    (listener) => {
      const query = motionQuery();
      query.addEventListener("change", listener);
      return () => query.removeEventListener("change", listener);
    },
    () => motionQuery().matches,
  );
}
