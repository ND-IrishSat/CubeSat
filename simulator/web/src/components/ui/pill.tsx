import type { ReactNode } from "react";
import { cva } from "class-variance-authority";
import type { Tone } from "@/lib/status";
import { cn } from "@/lib/utils";

const pillVariants = cva("pill", {
  variants: {
    tone: { ok: "pill-ok", info: "pill-info", warn: "pill-warn", danger: "pill-danger", idle: "pill-idle", gold: "pill-gold" },
  },
  defaultVariants: { tone: "idle" },
});

/** Status pill: solid fill, white bold text. It always carries a word. */
function Pill({ tone, className, children }: { tone: Tone; className?: string; children: ReactNode }) {
  return <span data-slot="pill" className={cn(pillVariants({ tone }), className)}>{children}</span>;
}

export { Pill, pillVariants };
