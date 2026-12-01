import { ExtensionContext } from "@foxglove/extension";

import { initOperatorPanel } from "./OperatorPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({
    name: "Robot Operator",
    initPanel: initOperatorPanel,
  });
}
