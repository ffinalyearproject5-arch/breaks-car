FROM nginx:alpine
COPY web_preview/ /usr/share/nginx/html/
ENV PORT=10000
EXPOSE 10000
CMD ["sh", "-c", "printf 'server { listen %s; root /usr/share/nginx/html; index index.html; location / { try_files $uri $uri/ /index.html; } }\n' \"$PORT\" > /etc/nginx/conf.d/default.conf && exec nginx -g 'daemon off;'"]
