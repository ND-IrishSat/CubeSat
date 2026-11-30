import { useEffect, useLayoutEffect, useRef, useState, type RefObject } from "react";

const ACTIVE = '[data-on="true"], [data-active]';

/**
 * Drives the single sliding thumb shared by segmented selectors and tab bars.
 * The thumb is one element that is moved (transform) and resized (width) to
 * sit under the active item. It is re-measured when the selection changes,
 * when the track or any item resizes, and when fonts finish loading, so it
 * never drifts out of alignment.
 */
export function useSlidingThumb(): {
  trackRef: RefObject<HTMLDivElement | null>;
  thumbRef: RefObject<HTMLSpanElement | null>;
  ready: boolean;
} {
  const trackRef = useRef<HTMLDivElement | null>(null);
  const thumbRef = useRef<HTMLSpanElement | null>(null);
  const [ready, setReady] = useState(false);

  useLayoutEffect(() => {
    const track = trackRef.current;
    const thumb = thumbRef.current;
    if (!track || !thumb) return;

    const place = () => {
      const active = track.querySelector<HTMLElement>(ACTIVE);
      if (!active) {
        thumb.style.opacity = "0";
        return;
      }
      thumb.style.opacity = "1";
      thumb.style.width = `${active.offsetWidth}px`;
      thumb.style.transform = `translateX(${active.offsetLeft}px)`;
    };
    place();

    const resize = new ResizeObserver(place);
    resize.observe(track);
    for (const child of track.children) resize.observe(child);
    const mutation = new MutationObserver(() => {
      for (const child of track.children) resize.observe(child);
      place();
    });
    mutation.observe(track, { subtree: true, childList: true, attributes: true, attributeFilter: ["data-on", "data-active"] });
    window.addEventListener("resize", place);
    document.fonts?.addEventListener?.("loadingdone", place);
    void document.fonts?.ready.then(place);

    return () => {
      resize.disconnect();
      mutation.disconnect();
      window.removeEventListener("resize", place);
      document.fonts?.removeEventListener?.("loadingdone", place);
    };
  }, []);

  // Turn the transition on only after the first placement, so the thumb does
  // not slide in from the left edge on load.
  useEffect(() => {
    const id = requestAnimationFrame(() => setReady(true));
    return () => cancelAnimationFrame(id);
  }, []);

  return { trackRef, thumbRef, ready };
}
