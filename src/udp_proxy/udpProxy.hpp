#ifndef CUDPROXY_H

#define CUDPROXY_H

#include <thread>         // std::thread
#include <mutex>          // std::mutex, std::unique_lock
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#ifndef MAXLINE
#define MAXLINE 65507 
#endif

namespace de
{
namespace comm
{
class CUDPProxy;
class CCallBack_UdpProxy
{
    public:

        virtual void OnMessageReceived (const de::comm::CUDPProxy * udp_proxy, const char * message, int len) {};
        virtual void OnConnected (const bool& connected) {};
};

class CUDPProxy
{

   public:

        CUDPProxy()
        {
            
        }
        
        ~CUDPProxy ();
        
    public:
        
        bool init(const char * targetIP, int broadcatsPort, const char * host, int listenningPort);
        void setCallback (CCallBack_UdpProxy * callback_udp_proxy)
        {
            m_callback_udp_proxy = callback_udp_proxy;
        }
        void start();
        void stop();
        /**
         * @return send() duration in usec, or a negative errno on failure.
         * The socket has SO_SNDTIMEO, so a long duration means the kernel
         * send buffer is congested (UDP backpressure signal).
         */
        std::int64_t sendMSG(const char * msg, const int length);

        bool isStarted() const { return m_starrted;}

        /**
         * @brief Sets the per-pair relay token (base64url from the 9008 reply).
         * Once set, the unit identifies socket1 by sending "DEU1"+token hello
         * datagrams instead of the 1-byte keepalive. Empty clears it
         * (built-in proxy / old relay: today's behaviour).
         */
        void setToken(const std::string& token_base64url);


    protected:
        
        void closeSockets();
        void startReceiver();

        void InternalReceiverEntry();
        bool setupSocketOptions();
        void sendKeepAlive();
    protected:
        struct sockaddr_in  *m_udpProxyServer = nullptr; 
        struct sockaddr_in  *m_ModuleAddress = nullptr; 
        int m_SocketFD = -1; 
        std::thread m_threadCreateUDPSocket;
        pthread_t m_thread;

        std::string m_JsonID;
        void (*m_OnReceive)(const char *, int len) = nullptr;

    protected:
        bool m_starrted = false;
        bool m_stopped_called = false;
        std::mutex m_lock;  

        char buffer[MAXLINE]; 

        CCallBack_UdpProxy * m_callback_udp_proxy = nullptr;
        
        static constexpr int UDP_RCV_TIMEOUT_MS = 1500;
        static constexpr int UDP_SND_TIMEOUT_MS = 1500;
        static constexpr int UDP_KEEPALIVE_MS   = 15000;
        static constexpr int UDP_HELLO_MS       = 5000;
        static constexpr int UDP_BUF_SIZE       = 4 * 1024 * 1024;
        std::chrono::steady_clock::time_point m_last_keepalive = std::chrono::steady_clock::now(); // wall-clock: UDP keepalive
        bool m_dns_resolved = false;
        std::vector<uint8_t> m_token;
};
}
}

#endif