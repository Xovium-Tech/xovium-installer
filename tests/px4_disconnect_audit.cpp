// Audit the existing bridge transport; no production behavior is changed.
#include "ue_px4/mavlink_link.hpp"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <iostream>
#include <stdexcept>
int main()
{
    try
    {
        ue_px4::MavlinkLink link;std::string error;
        auto check=[](bool b,const char* why){if(!b)throw std::runtime_error(why);};
        auto connectPeer=[&](){int fd=socket(AF_INET,SOCK_STREAM,0);sockaddr_in a{};a.sin_family=AF_INET;a.sin_addr.s_addr=htonl(INADDR_LOOPBACK);a.sin_port=htons(link.port());check(connect(fd,reinterpret_cast<sockaddr*>(&a),sizeof(a))==0,"connect failed");return fd;};
        check(link.listen(0,error),"listen failed");int peer=connectPeer();check(link.accept_client(1,error),"accept failed");close(peer);
        ue_px4::Controls controls;check(link.receive_controls(controls,1,error)==ue_px4::MavlinkLink::ReceiveResult::Disconnected,"closed peer not detected");std::cout<<error<<'\n';
        check(!link.accept_client(0,error),"unexpected in-place reconnection");std::cout<<"In-place reaccept rejected: "<<error<<'\n';
        link.close();check(link.listen(0,error),"explicit reset listen failed");peer=connectPeer();check(link.accept_client(1,error),"explicit reset accept failed");close(peer);link.close();
        std::cout<<"Disconnect detected; reconnect requires explicit transport reset. APX4Plane instead exits on disconnect.\n";return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
