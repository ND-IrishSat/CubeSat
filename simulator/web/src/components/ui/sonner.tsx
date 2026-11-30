import { Toaster as Sonner, type ToasterProps } from "sonner";

/** Toasts styled as a raised slab of the faceplate (see ".toast" in index.css). */
function Toaster(props: ToasterProps) {
  return <Sonner position="bottom-center" toastOptions={{ unstyled: true, classNames: { toast: "toast" } }} {...props} />;
}

export { Toaster };
