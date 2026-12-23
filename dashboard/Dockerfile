# Dashboard image, which serves the built web page

# Usage from the root of the repo:
#   docker build -f dashboard/Dockerfile -t inspector-dashboard .

FROM node:24-alpine AS build
WORKDIR /dashboard
COPY dashboard/package.json dashboard/package-lock.json ./
RUN npm ci
COPY dashboard .
# Address of the backend as the browser sees it, it becomes part of the page
ARG VITE_BACKEND_URL=http://localhost:8000
RUN npm run build

# Runs without root and listens on port 8080
FROM nginxinc/nginx-unprivileged:stable-alpine
COPY --from=build /dashboard/dist /usr/share/nginx/html
