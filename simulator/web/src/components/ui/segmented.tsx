import type { ReactNode } from "react";
import { Toggle } from "@base-ui/react/toggle";
import { ToggleGroup } from "@base-ui/react/toggle-group";
import { cn } from "@/lib/utils";
import { useSlidingThumb } from "./use-sliding-thumb";

export interface SegmentedOption<T extends string> {
  value: T;
  label: ReactNode;
  icon?: ReactNode;
}

interface SegmentedProps<T extends string> {
  value: T | null;
  onValueChange: (value: T) => void;
  options: readonly SegmentedOption<T>[];
  "aria-label": string;
  /** Use the primary color for the thumb. */
  accent?: boolean;
  disabled?: boolean;
  className?: string;
}

/** Sliding selector: a recessed track with one thumb that glides to the pick. */
function Segmented<T extends string>({ value, onValueChange, options, accent, disabled, className, ...props }: SegmentedProps<T>) {
  const { trackRef, thumbRef, ready } = useSlidingThumb();
  return (
    <ToggleGroup
      ref={trackRef}
      data-slot="segmented"
      data-ready={ready}
      aria-label={props["aria-label"]}
      className={cn("seg well", accent && "seg-accent", className)}
      value={value === null ? [] : [value]}
      disabled={disabled}
      onValueChange={(next) => {
        // Clicking the current pick must not clear it: exactly one is always on.
        const picked = next[0];
        if (picked !== undefined && picked !== value) onValueChange(picked);
      }}
    >
      <span ref={thumbRef} className="seg-thumb" aria-hidden="true" />
      {options.map((option) => (
        <Toggle
          key={option.value}
          value={option.value}
          className="seg-item"
          data-on={option.value === value}
          onClick={(event) => event.currentTarget.scrollIntoView({ block: "nearest", inline: "nearest" })}
        >
          {option.icon}
          {option.label}
        </Toggle>
      ))}
    </ToggleGroup>
  );
}

export { Segmented };
