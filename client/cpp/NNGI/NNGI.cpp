// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "pch.h"
#include "NNGI.h"

#include <nng/nng.h>
#include <nng/protocol/pair0/pair.h>
#include <nng/protocol/reqrep0/req.h>


namespace nngi
{

NNGI_DECL int nng_aio_alloc(nng_aio **aiop, void (*cb)(void *), void *arg)
{
    return (::nng_aio_alloc(reinterpret_cast<::nng_aio**>(aiop), cb, arg));
}



NNGI_DECL void nng_aio_cancel(nng_aio *aio)
{
    ::nng_aio_cancel(reinterpret_cast<::nng_aio*>(aio));
}



NNGI_DECL nng_msg *nng_aio_get_msg(nng_aio *aio)
{
    return (reinterpret_cast<nng_msg*>(::nng_aio_get_msg(reinterpret_cast<::nng_aio*>(aio))));
}



NNGI_DECL void nng_aio_reap(nng_aio *aio)
{
    ::nng_aio_reap(reinterpret_cast<::nng_aio*>(aio));
}



NNGI_DECL int nng_aio_result(nng_aio *aio)
{
    return (::nng_aio_result(reinterpret_cast<::nng_aio*>(aio)));
}



NNGI_DECL int nng_close(nng_socket s)
{
    return (::nng_close(*reinterpret_cast<::nng_socket*>(&s)));
}



NNGI_DECL int nng_ctx_close(nng_ctx ctx)
{
    return (::nng_ctx_close(*reinterpret_cast<::nng_ctx*>(&ctx)));
}



NNGI_DECL int nng_ctx_open(nng_ctx *ctxp, nng_socket s)
{
    return (::nng_ctx_open(reinterpret_cast<::nng_ctx*>(ctxp), *reinterpret_cast<::nng_socket*>(&s)));
}



NNGI_DECL void nng_ctx_recv(nng_ctx ctx, nng_aio *aio)
{
    ::nng_ctx_recv(*reinterpret_cast<::nng_ctx*>(&ctx), reinterpret_cast<::nng_aio*>(aio));
}



NNGI_DECL int nng_ctx_sendmsg(nng_ctx ctx, nng_msg *msg, int flags)
{
    return (::nng_ctx_sendmsg(*reinterpret_cast<::nng_ctx*>(&ctx), reinterpret_cast<::nng_msg*>(msg), flags));
}



NNGI_DECL int nng_dial(nng_socket sid, const char *addr, nng_dialer *dp, int flags)
{
    return (::nng_dial(*reinterpret_cast<::nng_socket*>(&sid), addr, reinterpret_cast<::nng_dialer*>(dp), flags));
}



NNGI_DECL void nng_free(void *buf, size_t sz)
{
    return (::nng_free(buf, sz));
}



NNGI_DECL int nng_msg_alloc(nng_msg **msgp, size_t sz)
{
    return (::nng_msg_alloc(reinterpret_cast<::nng_msg**>(msgp), sz));
}



NNGI_DECL int nng_msg_append(nng_msg *msg, const void *val, size_t sz)
{
    return (::nng_msg_append(reinterpret_cast<::nng_msg*>(msg), val, sz));
}



NNGI_DECL void *nng_msg_body(nng_msg *msg)
{
    return (::nng_msg_body(reinterpret_cast<::nng_msg*>(msg)));
}



NNGI_DECL void nng_msg_free(nng_msg *msg)
{
    ::nng_msg_free(reinterpret_cast<::nng_msg*>(msg));
}



NNGI_DECL size_t nng_msg_len(const nng_msg *msg)
{
    return (::nng_msg_len(reinterpret_cast<const ::nng_msg*>(msg)));
}



NNGI_DECL int nng_pair0_open(nng_socket *sid)
{
    return (::nng_pair0_open(reinterpret_cast<::nng_socket*>(sid)));
}



NNGI_DECL int nng_recv(nng_socket s, void *buf, size_t *szp, int flags)
{
    return (::nng_recv(*reinterpret_cast<::nng_socket*>(&s), buf, szp, flags));
}



NNGI_DECL int nng_req0_open(nng_socket *sid)
{
    return (::nng_req0_open(reinterpret_cast<::nng_socket*>(sid)));
}



NNGI_DECL int nng_send(nng_socket s, void *buf, size_t len, int flags)
{
    return (::nng_send(*reinterpret_cast<::nng_socket*>(&s), buf, len, flags));
}



NNGI_DECL int nng_socket_set_ms(nng_socket id, const char *n, nng_duration v)
{
    return (::nng_socket_set_ms(*reinterpret_cast<::nng_socket*>(&id), n, v));
}



NNGI_DECL const char *nng_strerror(int num)
{
    return (::nng_strerror(num));
}



NNGI_DECL const char* nng_version(void)
{
    return (::nng_version());
}


} //namespace nngisolated
