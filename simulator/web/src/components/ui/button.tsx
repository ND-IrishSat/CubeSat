import { Button as ButtonPrimitive } from "@base-ui/react/button";
import { cva, type VariantProps } from "class-variance-authority";
import { cn } from "@/lib/utils";

// A push key. The recipe (raised gradient, drop shadow, pressed-in state)
// lives in index.css under ".key"; variants only swap the two gradient stops.
// There are five variants and no ghost: every key is a physical object.
const buttonVariants = cva("key", {
  variants: {
    variant: {
      primary: "key-primary",
      secondary: "key-secondary",
      outline: "",
      destructive: "key-destructive",
      /** Notre Dame gold in both themes: back to live from the replay. */
      live: "key-live",
    },
    size: {
      default: "",
      sm: "key-sm",
      round: "key-round",
    },
  },
  defaultVariants: { variant: "outline", size: "default" },
});

type ButtonProps = Omit<ButtonPrimitive.Props, "className"> &
  VariantProps<typeof buttonVariants> & { className?: string };

function Button({ className, variant, size, ...props }: ButtonProps) {
  return <ButtonPrimitive data-slot="button" className={cn(buttonVariants({ variant, size }), className)} {...props} />;
}

export { Button, buttonVariants };
