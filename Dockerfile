FROM node:20-alpine
WORKDIR /app
COPY server.js ./
COPY web_preview ./web_preview
ENV PORT=10000
EXPOSE 10000
CMD ["node", "server.js"]
