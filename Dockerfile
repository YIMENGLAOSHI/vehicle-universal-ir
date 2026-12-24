FROM python:3.12-slim
WORKDIR /app
COPY . .
CMD ["python", "tools/vehicle_check.py", "selftest"]
