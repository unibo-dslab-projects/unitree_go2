// Tests of the link to the backend, against a TLS server in the same process.
#include "vcortex_bridge/ingest_client.hpp"

#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include <boost/asio/buffer.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/read.hpp>
#include <boost/asio/ssl.hpp>
#include <openssl/ec.h>
#include <openssl/evp.h>
#include <openssl/x509.h>

namespace vcortex_bridge {
    namespace {
        namespace ssl = boost::asio::ssl;
        using tcp = boost::asio::ip::tcp;

        // a server with its own new self-signed certificate
        class TlsServer {
        public:
            TlsServer()
            {
                const std::unique_ptr<EVP_PKEY_CTX, decltype(&EVP_PKEY_CTX_free)> generator(
                    EVP_PKEY_CTX_new_id(EVP_PKEY_EC, nullptr), &EVP_PKEY_CTX_free);
                EVP_PKEY *key = nullptr;
                EVP_PKEY_keygen_init(generator.get());
                EVP_PKEY_CTX_set_ec_paramgen_curve_nid(generator.get(), NID_X9_62_prime256v1);
                EVP_PKEY_keygen(generator.get(), &key);

                X509 *certificate = X509_new();
                X509_gmtime_adj(X509_getm_notBefore(certificate), 0);
                X509_gmtime_adj(X509_getm_notAfter(certificate), 3600);
                X509_set_pubkey(certificate, key);
                X509_sign(certificate, key, EVP_sha256());

                SSL_CTX_use_certificate(tls_.native_handle(), certificate);
                SSL_CTX_use_PrivateKey(tls_.native_handle(), key);
                X509_free(certificate);
                EVP_PKEY_free(key);
            }

            std::string port() const
            {
                return std::to_string(acceptor_.local_endpoint().port());
            }

            // the first bytes one client sends inside TLS; empty when it leaves without sending any
            std::string first_bytes()
            {
                ssl::stream<tcp::socket> client(io_, tls_);
                acceptor_.accept(client.next_layer());
                client.handshake(ssl::stream_base::server);
                std::array<char, 11> bytes{};
                boost::system::error_code error;
                const std::size_t size = boost::asio::read(client, boost::asio::buffer(bytes), error);
                return std::string(bytes.data(), size);
            }

        private:
            boost::asio::io_context io_;
            ssl::context tls_{ssl::context::tls_server};
            tcp::acceptor acceptor_{io_, tcp::endpoint(boost::asio::ip::address_v4::loopback(), 0)};
        };

        class IngestClientTest : public ::testing::Test {
        protected:
            IngestClientTest()
                : folder_(
                      std::filesystem::temp_directory_path() /
                      ("ingest_client_test_" +
                       std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()))),
                  trust_file_(folder_ / "backend.sha256")
            {
                std::filesystem::remove_all(folder_);
            }

            ~IngestClientTest() override
            {
                std::filesystem::remove_all(folder_);
            }

            std::string first_bytes_to(TlsServer &server)
            {
                const IngestClient client("127.0.0.1", server.port(), "hello", trust_file_, [](const std::string &) {});
                return server.first_bytes();
            }

            std::filesystem::path folder_;
            std::filesystem::path trust_file_;
        };

        TEST_F(IngestClientTest, TalksToTheSameBackendAgain)
        {
            TlsServer backend;

            EXPECT_EQ(first_bytes_to(backend), "GET /ingest");
            EXPECT_EQ(first_bytes_to(backend), "GET /ingest");
        }

        // the hello holds the token: another server must not even get the request before it
        TEST_F(IngestClientTest, SendsNothingToAnotherBackend)
        {
            TlsServer backend;
            TlsServer impostor;
            first_bytes_to(backend);

            EXPECT_EQ(first_bytes_to(impostor), "");
        }
    }
}
