#!/bin/bash
set -eux -o pipefail

# Install the webserver
apt-get -y install nginx

# Student Robotics' kit-ui, at a fixed release: psc-ui.js builds on its page (the
# toolbar and camera window), so a newer release must be checked before it's used.
# To update: change both lines, build, and check the camera, calibration, settings
# and gamepad windows.
UI_VERSION_SR="2026.0.2"
UI_SHA256="a6aef902b751396d59901a322f217ec41198e18546576944942aa178a26ce5b3"
UI_ZIP_URL="https://github.com/srobo/kit-ui/releases/download/${UI_VERSION_SR}/kit-ui-${UI_VERSION_SR}.zip"

mkdir /tmp/webui
curl --fail --location --silent --show-error "$UI_ZIP_URL" -o /tmp/webui/webui.zip
echo "${UI_SHA256}  /tmp/webui/webui.zip" | sha256sum -c -

# Move website to webserver dir
unzip /tmp/webui/webui.zip -d /tmp/webui/

mkdir /usr/share/kit-ui
mv /tmp/webui/dist/* /usr/share/kit-ui/
# PSC additions to the main UI: camera calibration dialog, uncalibrated-camera
# banner and multi-camera view. /calibrate redirects to the dialog.
install -o root -g root -m 644 /tmp/packer/webui/calibrate.html /usr/share/kit-ui/calibrate.html
install -o root -g root -m 644 /tmp/packer/webui/psc-ui.js /usr/share/kit-ui/psc-ui.js
install -o root -g root -m 644 /tmp/packer/webui/psc-ui.css /usr/share/kit-ui/psc-ui.css
# The version in the address makes browsers load the new script after an OS update.
UI_VERSION="$(echo "${SROBO_VERSION:-local}" | tr -c 'A-Za-z0-9.\n-' '-')"
sed -i "s|</body>|<script src=\"/psc-ui.js?v=${UI_VERSION}\" defer></script></body>|" /usr/share/kit-ui/index.html
grep -q "psc-ui.js?v=${UI_VERSION}" /usr/share/kit-ui/index.html

chown -R root:www-data /usr/share/kit-ui
chmod -R 755 /usr/share/kit-ui

# Set config
rm /etc/nginx/sites-enabled/default
mv /tmp/packer/webui/kit-ui.nginx /etc/nginx/sites-enabled/

nginx -t
systemctl enable nginx.service
