import type { LucideIcon } from "lucide-react";
import type { ReactNode } from "react";

import { cn } from "../../lib/utils";

/** A titled card grouping one part of a page, in the look of the host's own
 * settings cards, which stand below it on an Agent page. */
export function Section({
  title,
  icon: Icon,
  description,
  actions,
  className,
  children,
}: {
  title: string;
  icon?: LucideIcon;
  description?: string;
  actions?: ReactNode;
  className?: string;
  children: ReactNode;
}) {
  return (
    <section
      className={cn(
        "map:flex map:flex-col map:gap-2 map:rounded-lg map:border map:border-border-default map:bg-bg-secondary map:px-3 map:pb-3 map:pt-2",
        className,
      )}
    >
      <div className="map:flex map:min-h-8 map:items-center map:gap-2">
        {Icon && <Icon size={14} className="map:shrink-0 map:text-text-tertiary" aria-hidden />}
        <h3 className="map:text-[13px] map:font-medium map:text-text-primary">{title}</h3>
        {actions && <div className="map:ml-auto map:flex map:items-center map:gap-1">{actions}</div>}
      </div>
      {description && <p className="map:max-w-prose map:text-xs map:text-text-secondary">{description}</p>}
      {children}
    </section>
  );
}
