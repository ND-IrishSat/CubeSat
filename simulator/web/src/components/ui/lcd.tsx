import type { CSSProperties, ReactNode } from "react";
import { cva, type VariantProps } from "class-variance-authority";
import { cn } from "@/lib/utils";

const lcdVariants = cva("lcd num", {
  variants: {
    size: { plate: "lcd-plate", readout: "lcd-readout", cell: "lcd-cell" },
  },
  defaultVariants: { size: "cell" },
});

interface LcdProps extends VariantProps<typeof lcdVariants> {
  label: string;
  children: ReactNode;
  className?: string;
  style?: CSSProperties;
}

/** Recessed readout: a small caption over a mono value on a gauge face. */
function Lcd({ label, size, className, style, children }: LcdProps) {
  return (
    <div data-slot="lcd" className={cn(lcdVariants({ size }), className)} style={style}>
      <span className="lcd-label">{label}</span>
      <output className="lcd-value">{children}</output>
    </div>
  );
}

export { Lcd, lcdVariants };
