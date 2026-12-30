#!/usr/bin/env bash
set -euo pipefail

repository_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
secret_directory="${repository_root}/.secrets/android_moba_teleop"
server_name="${1:-}"

if [[ -z "${server_name}" ]]; then
    echo "Usage: $0 COMPUTER_IP_OR_DNS_NAME" >&2
    exit 2
fi
if [[ -e "${secret_directory}" || -L "${secret_directory}" ]]; then
    echo "Refusing to overwrite existing Android teleop credentials in ${secret_directory}" >&2
    exit 2
fi
if ! command -v openssl >/dev/null 2>&1; then
    echo "openssl is required" >&2
    exit 2
fi

umask 077
mkdir -p "${repository_root}/.secrets"
mkdir "${secret_directory}"
if [[ "${server_name}" =~ ^[0-9a-fA-F:.]+$ ]]; then
    subject_alternative_name="IP:${server_name}"
else
    subject_alternative_name="DNS:${server_name}"
fi

openssl genpkey -algorithm RSA -pkeyopt rsa_keygen_bits:3072 \
    -out "${secret_directory}/ca.key"
openssl req -x509 -new -sha256 -days 3650 \
    -key "${secret_directory}/ca.key" \
    -subj "/CN=teleop-fps local research CA" \
    -out "${secret_directory}/ca.crt"
openssl genpkey -algorithm RSA -pkeyopt rsa_keygen_bits:3072 \
    -out "${secret_directory}/server.key"
openssl req -new -sha256 \
    -key "${secret_directory}/server.key" \
    -subj "/CN=${server_name}" \
    -addext "subjectAltName=${subject_alternative_name}" \
    -out "${secret_directory}/server.csr"
openssl x509 -req -sha256 -days 825 \
    -in "${secret_directory}/server.csr" \
    -CA "${secret_directory}/ca.crt" \
    -CAkey "${secret_directory}/ca.key" \
    -CAcreateserial \
    -copy_extensions copy \
    -out "${secret_directory}/server.crt"
openssl rand -hex 32 > "${secret_directory}/operator.token"
chmod 600 "${secret_directory}/ca.key" "${secret_directory}/server.key" \
    "${secret_directory}/operator.token"
chmod 644 "${secret_directory}/ca.crt" "${secret_directory}/server.crt"

echo "Created TLS credentials for ${server_name}."
echo "Install this CA certificate on the fixed research phone:"
echo "  ${secret_directory}/ca.crt"
echo "Enter this token once in the app settings:"
echo "  ${secret_directory}/operator.token"
