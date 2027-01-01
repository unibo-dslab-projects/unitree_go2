#include "vcortex_bridge/ingest_client.hpp"
#include "vcortex_bridge/trust.hpp"

#include <algorithm>
#include <array>
#include <exception>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <utility>

#include <boost/algorithm/hex.hpp>
#include <boost/asio/buffer.hpp>
#include <boost/asio/post.hpp>
#include <openssl/evp.h>
#include <openssl/ssl.h>
#include <openssl/x509.h>

namespace vcortex_bridge {
    namespace {
        namespace beast = boost::beast;
        namespace websocket = beast::websocket;
        namespace ssl = boost::asio::ssl;
        using tcp = boost::asio::ip::tcp;

        constexpr std::chrono::seconds kConnectTimeout{5};
        // the backend answers our pings; silent this long means the wi-fi is gone,
        // where tcp alone takes minutes to notice
        constexpr std::chrono::seconds kIdleTimeout{5};
        constexpr std::chrono::seconds kFirstRetry{1};
        constexpr std::chrono::seconds kLastRetry{10};

        // as `openssl x509 -fingerprint -sha256` prints it, without the colons
        std::string certificate_fingerprint(SSL *connection)
        {
            const std::unique_ptr<X509, decltype(&X509_free)> certificate(
                SSL_get_peer_certificate(connection), &X509_free);
            std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
            unsigned int size = 0;
            if (!certificate || X509_digest(certificate.get(), EVP_sha256(), digest.data(), &size) != 1) {
                throw std::runtime_error("the backend sent no usable certificate");
            }
            std::string fingerprint;
            boost::algorithm::hex(digest.begin(), digest.begin() + size, std::back_inserter(fingerprint));
            return fingerprint;
        }
    }  // namespace

    IngestClient::IngestClient(
        std::string host, std::string port, std::string hello, std::filesystem::path trust_file, Log log)
        : host_(std::move(host)), port_(std::move(port)), hello_(std::move(hello)), trust_file_(std::move(trust_file)),
          log_(std::move(log))
    {
        // no authority signs the backend's certificate: on_tls_handshake checks its fingerprint instead
        tls_.set_verify_mode(ssl::verify_none);
        SSL_CTX_set_min_proto_version(tls_.native_handle(), TLS1_2_VERSION);
        connect();
        thread_ = std::thread([this]() { io_.run(); });
    }

    IngestClient::~IngestClient()
    {
        io_.stop();
        thread_.join();
    }

    std::uint64_t IngestClient::session() const
    {
        return session_;
    }

    void IngestClient::send(std::uint64_t session, std::string frame)
    {
        boost::asio::post(io_, [this, session, frame = std::move(frame)]() mutable {
            if (session != session_) {
                return;
            }
            queue_.push_back(std::move(frame));
            if (queue_.size() == 1) {
                write_next();  // otherwise the write already running takes it next
            }
        });
    }

    void IngestClient::connect()
    {
        failed_ = false;
        queue_.clear();
        reply_.clear();
        socket_.emplace(io_, tls_);
        resolver_.async_resolve(host_, port_, [this](beast::error_code error, tcp::resolver::results_type endpoints) {
            if (error) {
                return fail("resolve", error);
            }
            beast::get_lowest_layer(*socket_).expires_after(kConnectTimeout);
            beast::get_lowest_layer(*socket_).async_connect(endpoints, [this](beast::error_code error, tcp::endpoint) {
                if (error) {
                    return fail("connect", error);
                }
                on_connect();
            });
        });
    }

    void IngestClient::on_connect()
    {
        beast::get_lowest_layer(*socket_).expires_after(kConnectTimeout);
        socket_->next_layer().async_handshake(ssl::stream_base::client, [this](beast::error_code error) {
            if (error) {
                return fail("tls handshake", error);
            }
            on_tls_handshake();
        });
    }

    void IngestClient::on_tls_handshake()
    {
        try {
            const std::string fingerprint = certificate_fingerprint(socket_->next_layer().native_handle());
            switch (check_fingerprint(trust_file_, fingerprint)) {
            case Trust::kFirstUse:
                log_("first connection: trusting certificate " + fingerprint + ", saved in " + trust_file_.string());
                break;
            case Trust::kKnown:
                break;
            case Trust::kChanged:
                return retry(
                    "REFUSED: the backend's certificate changed to " + fingerprint +
                    ", token not sent. If you made a new one on the laptop, delete " + trust_file_.string());
            }
        } catch (const std::exception &error) {
            return retry(std::string("certificate check failed: ") + error.what());
        }

        // from here the websocket keeps its own timeouts
        beast::get_lowest_layer(*socket_).expires_never();
        websocket::stream_base::timeout timeout{};
        timeout.handshake_timeout = kConnectTimeout;
        timeout.idle_timeout = kIdleTimeout;
        timeout.keep_alive_pings = true;
        socket_->set_option(timeout);

        socket_->async_handshake(host_ + ":" + port_, "/ingest", [this](beast::error_code error) {
            if (error) {
                return fail("handshake", error);
            }
            on_handshake();
        });
    }

    // a refused hello (bad token, another source connected) comes back as a close with a reason
    void IngestClient::on_handshake()
    {
        socket_->text(true);
        socket_->async_write(boost::asio::buffer(hello_), [this](beast::error_code error, std::size_t) {
            if (error) {
                return fail("hello", error);
            }
            socket_->async_read(reply_, [this](beast::error_code error, std::size_t) {
                if (error) {
                    return fail("welcome", error);
                }
                on_welcome();
            });
        });
    }

    void IngestClient::on_welcome()
    {
        reply_.clear();
        socket_->binary(true);
        retry_delay_ = kFirstRetry;
        session_ = ++last_session_;
        log_("connected to " + host_ + ":" + port_);
        read_next();
    }

    // the backend only ever sends resync now; reading also answers its pings and sees its close
    void IngestClient::read_next()
    {
        socket_->async_read(reply_, [this](beast::error_code error, std::size_t) {
            if (error) {
                return fail("read", error);
            }
            if (beast::buffers_to_string(reply_.data()).find("resync") != std::string::npos) {
                session_ = ++last_session_;
                // keep only the frame being written: the rest belongs to the old map
                if (queue_.size() > 1) {
                    queue_.erase(queue_.begin() + 1, queue_.end());
                }
                log_("backend asked for a full map");
            }
            reply_.clear();
            read_next();
        });
    }

    void IngestClient::write_next()
    {
        socket_->async_write(boost::asio::buffer(queue_.front()), [this](beast::error_code error, std::size_t) {
            if (error) {
                return fail("write", error);
            }
            queue_.pop_front();
            if (!queue_.empty()) {
                write_next();
            }
        });
    }

    void IngestClient::fail(const std::string &step, beast::error_code error)
    {
        std::string message = step + " failed: " + error.message();
        if (error == websocket::error::closed) {
            const auto &reason = socket_->reason().reason;
            message += " (" + std::string(reason.data(), reason.size()) + ")";
        }
        retry(message);
    }

    void IngestClient::retry(const std::string &reason)
    {
        if (failed_) {
            return;
        }
        failed_ = true;
        session_ = 0;
        log_(reason + ", retry in " + std::to_string(retry_delay_.count()) + " s");

        // also ends the other pending operation, which then lands here and returns
        beast::get_lowest_layer(*socket_).close();
        retry_timer_.expires_after(retry_delay_);
        retry_timer_.async_wait([this](beast::error_code) { connect(); });
        retry_delay_ = std::min(retry_delay_ * 2, kLastRetry);
    }
}
