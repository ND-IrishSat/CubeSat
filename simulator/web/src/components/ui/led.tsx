import { cn } from "@/lib/utils";

export type LedColor = "green" | "gold" | "red" | "off";

const classes: Record<LedColor, string> = { green: "", gold: "led-gold", red: "led-red", off: "led-off" };

/** Indicator lamp. Decorative: always pair it with a word. */
function Led({ color = "green", className }: { color?: LedColor; className?: string }) {
  return <span aria-hidden="true" className={cn("led", classes[color], className)} />;
}

export { Led };
