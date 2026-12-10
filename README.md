# Shotwell website

Static HTML, CSS, JavaScript, and public media for [shotwell.ai](https://shotwell.ai).

## Preview

Run `python3 -m http.server 8765 --bind 127.0.0.1` from this directory and open
<http://127.0.0.1:8765/>. No package installation or build step is needed.

## Publishing

GitHub Pages serves the repository root on `main`. `CNAME` sets the custom domain
to `shotwell.ai`; `.nojekyll` preserves the static asset directories as written.

The contact page links to email and scheduling. This repository has no application
server, authentication service, storage credentials, or database dependency.
Keep private services and customer data outside this repository.
