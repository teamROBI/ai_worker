#!/usr/bin/env bash
set -euo pipefail

app_dir="$(cd -- "$(dirname -- "$0")" && pwd -P)"
cd -- "$app_dir"

for executable in node npm dpkg dpkg-deb; do
  if ! command -v "$executable" >/dev/null; then
    printf 'Install %s before building the AI Worker Console package.\n' "$executable" >&2
    exit 1
  fi
done

architecture="$(dpkg --print-architecture)"
case "$(node -p 'process.platform + "/" + process.arch')/$architecture" in
  linux/x64/amd64|linux/arm64/arm64) ;;
  *) echo "Build on a matching amd64 or arm64 Ubuntu system." >&2; exit 1 ;;
esac
if ! node -e 'const [major, minor] = process.versions.node.split(".").map(Number); process.exit(major > 22 || (major === 22 && minor >= 12) ? 0 : 1)'; then
  echo "Node.js 22.12 or newer is required to build the package." >&2
  exit 1
fi

npm ci --no-audit --no-fund
node node_modules/electron/install.js

version="$(node -p 'require("./package.json").version')"
package_name="ai-worker-robot-manager"
identity="local.aiworker.RobotManager"
printf -v name '%s_%s_%s.deb' "$package_name" "$version" "$architecture"
install -d -- "$app_dir/dist"
stage="$(mktemp -d "$app_dir/dist/.package.XXXXXX")"
trap 'rm -rf -- "$stage"' EXIT
root="$stage/root"
app_path="$root/opt/$package_name"
install -d -- "$app_path/resources/app" "$root/DEBIAN"
cp -a -- node_modules/electron/dist/. "$app_path/"
mv -- "$app_path/electron" "$app_path/$package_name"
# dpkg installs this Electron sandbox helper owned by root with setuid mode.
chmod 4755 -- "$app_path/chrome-sandbox"
install -m 0644 -- package.json main.cjs preload.cjs robot.cjs preview.cjs "$app_path/resources/app/"
cp -R -- ui preview-assets "$app_path/resources/app/"
install -Dm0644 -- assets/icon.svg "$app_path/resources/app/assets/icon.svg"
dashboard="$app_dir/../../robot/manager/static"
install -d -- "$app_path/resources/app/preview-static"
install -m 0644 -- "$dashboard"/{index.html,app.js,layout.js,robot_viewer.js,style.css,mobile.css,console.svg} "$app_path/resources/app/preview-static/"
install -Dm0644 -- "packaging/$identity.desktop" "$root/usr/share/applications/$identity.desktop"
install -Dm0644 -- assets/icon.svg "$root/usr/share/icons/hicolor/scalable/apps/$identity.svg"

cat > "$root/DEBIAN/control" <<EOF
Package: $package_name
Version: $version
Section: utils
Priority: optional
Architecture: $architecture
Maintainer: AI Worker Console <local@aiworker.invalid>
Depends: openssh-client, libgtk-3-0t64 | libgtk-3-0, libglib2.0-0t64 | libglib2.0-0, libnss3, libnspr4, libatk1.0-0t64 | libatk1.0-0, libatk-bridge2.0-0t64 | libatk-bridge2.0-0, libatspi2.0-0t64 | libatspi2.0-0, libcups2t64 | libcups2, libdbus-1-3, libcairo2, libpango-1.0-0, libx11-6, libxcomposite1, libxdamage1, libxext6, libxfixes3, libxrandr2, libgbm1, libxcb1, libxkbcommon0, libasound2t64 | libasound2, libudev1, libexpat1, libc6 (>= 2.35), libgcc-s1
Description: Ubuntu app for AI Worker Console
 Start and stop the robot PC's console service over SSH and display its
 operator dashboard in a dedicated desktop window.
EOF

dpkg-deb --root-owner-group -Zzstd --build "$root" "$stage/$name"
mv -f -- "$stage/$name" "$app_dir/dist/$name"
printf 'Package built at %s\n' "$app_dir/dist/$name"
