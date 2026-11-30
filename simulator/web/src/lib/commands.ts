import { toast } from "sonner";
import { postCommand, type Command } from "./api";

/** Send a command; report a refusal as a toast. The stream stays the source of truth. */
export async function send(command: Command): Promise<boolean> {
  const result = await postCommand(command);
  if (!result.ok) toast.error(`Command "${command.cmd}" failed: ${result.error}`);
  return result.ok;
}
