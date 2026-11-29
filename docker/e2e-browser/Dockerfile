# Scripted browser for the end-to-end tests (UC-015, UC-016, UC-017): the
# official Playwright image (Ubuntu 24.04 noble, arm64 and amd64, browsers
# preinstalled) plus the matching Playwright Python package.
#
# Build: docker build -t romi-e2e-browser docker/e2e-browser
FROM mcr.microsoft.com/playwright/python:v1.49.1-noble
RUN pip install --no-cache-dir playwright==1.49.1
