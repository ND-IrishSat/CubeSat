import { faMoon, faSun } from "@fortawesome/free-solid-svg-icons";
import { FontAwesomeIcon } from "@fortawesome/react-fontawesome";
import { Segmented, type SegmentedOption } from "@/components/ui/segmented";
import type { Theme } from "@/lib/theme";

const OPTIONS: SegmentedOption<Theme>[] = [
  { value: "light", label: "Light", icon: <FontAwesomeIcon icon={faSun} /> },
  { value: "dark", label: "Dark", icon: <FontAwesomeIcon icon={faMoon} /> },
];

export function ThemeToggle({ theme, onChange }: { theme: Theme; onChange: (theme: Theme) => void }) {
  return <Segmented aria-label="Theme" value={theme} onValueChange={onChange} options={OPTIONS} />;
}
