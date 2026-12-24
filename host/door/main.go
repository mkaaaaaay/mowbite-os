// The TLS door of the mower: takes the encrypted connections of the app and Home Assistant and passes them on to the
// services of the mower on 127.0.0.1, by path. /mqtt: the broker (WebSocket only); /camera/webrtc/ and /camera/mjpeg/:
// the pictures; everything else: the app. Only the standard library. mowbite-host (host/mowbite_host/door.py) starts it
// with the key of the mower; who may do what is up to the broker.
package main

import (
	"bufio"
	"context"
	"crypto/tls"
	"flag"
	"log"
	"net"
	"net/http"
	"net/http/httputil"
	"net/url"
	"os"
	"path/filepath"
	"strings"
	"sync"
	"time"
)

const (
	// What a client may send at most besides the messages of its WebSocket: an offer of WebRTC.
	bodyLimit   = 64 << 10
	headerLimit = 16 << 10
	idleTime    = 2 * time.Minute
	// A client that takes nothing for this long is gone.
	writeTime = 30 * time.Second
	// Connections at once over all paths, and of one address, so that no single device takes all; the broker counts its
	// own.
	connections = 160
	perAddress  = 32
	// What the kernel holds of a connection in each direction. It counts for the memory of the unit, and by itself it
	// grows to megabytes for a client that asks much and reads nothing.
	buffer = 64 << 10
	// How long a service of this host may take for a connection.
	dialTime = 5 * time.Second
)

// How long the handshake and the fields of a request may take, and its body; how long a client has to end its side of a
// WebSocket the broker ended.
var headerTime, bodyTime, endTime = 10 * time.Second, 10 * time.Second, 5 * time.Second

// backends: host:port of each service.
type backends struct{ mqtt, webrtc, mjpeg, web string }

// limited closes every connection over the limits at once. free: those of this host take no place, so that mowbite-host
// sees the door open however many others come.
type limited struct {
	net.Listener
	free      func(host string) bool
	all, each int
	mu        sync.Mutex
	open      int
	from      map[string]int
}

func limit(l net.Listener, all, each int) *limited {
	return &limited{Listener: l, all: all, each: each, from: map[string]int{}}
}

// guarded: l with the limits of the door.
func guarded(l net.Listener) *limited {
	made := limit(l, connections, perAddress)
	made.free = loopback
	return made
}

func (l *limited) Accept() (net.Conn, error) {
	for {
		c, err := l.Listener.Accept()
		if err != nil {
			return nil, err
		}
		small(c)
		host, _, _ := net.SplitHostPort(c.RemoteAddr().String())
		if l.free != nil && l.free(host) {
			return &placed{Conn: c, leave: func() {}}, nil
		}
		if l.take(host) {
			return &placed{Conn: c, leave: func() { l.leave(host) }}, nil
		}
		c.Close()
	}
}

func loopback(host string) bool {
	return net.ParseIP(host).IsLoopback()
}

func (l *limited) take(host string) bool {
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.open >= l.all || l.from[host] >= l.each {
		return false
	}
	l.open++
	l.from[host]++
	return true
}

func (l *limited) leave(host string) {
	l.mu.Lock()
	defer l.mu.Unlock()
	l.open--
	if l.from[host]--; l.from[host] == 0 {
		delete(l.from, host)
	}
}

// placed gives its place back once, however often it is closed, and never waits for a client that takes nothing.
type placed struct {
	net.Conn
	once  sync.Once
	leave func()
}

func (p *placed) Close() error {
	p.once.Do(p.leave)
	return p.Conn.Close()
}

func (p *placed) Write(b []byte) (int, error) {
	p.Conn.SetWriteDeadline(time.Now().Add(writeTime))
	return p.Conn.Write(b)
}

func small(c net.Conn) {
	if t, ok := c.(*net.TCPConn); ok {
		t.SetReadBuffer(buffer)
		t.SetWriteBuffer(buffer)
	}
}

func dialService(ctx context.Context, network, address string) (net.Conn, error) {
	c, err := (&net.Dialer{Timeout: dialTime}).DialContext(ctx, network, address)
	if err == nil {
		small(c)
	}
	return c, err
}

// ending is the answer to a WebSocket: once the broker ended it, its place is free soon, also when the client is gone.
type ending struct{ http.ResponseWriter }

func (e ending) Unwrap() http.ResponseWriter { return e.ResponseWriter }

func (e ending) Hijack() (net.Conn, *bufio.ReadWriter, error) {
	c, both, err := http.NewResponseController(e.ResponseWriter).Hijack()
	if err != nil {
		return nil, nil, err
	}
	return ended{c}, both, nil
}

type ended struct{ net.Conn }

func (e ended) CloseWrite() error {
	e.SetReadDeadline(time.Now().Add(endTime))
	if c, ok := e.Conn.(interface{ CloseWrite() error }); ok {
		return c.CloseWrite()
	}
	return nil
}

func websocket(r *http.Request) bool {
	return r.Method == http.MethodGet && strings.EqualFold(r.Header.Get("Upgrade"), "websocket")
}

// proxy passes requests on to backend, prefix taken off the path (the whole path for the broker, which has one only)
// and put before the path a Location names.
func proxy(backend, prefix string) http.Handler {
	target := &url.URL{Scheme: "http", Host: backend}
	return &httputil.ReverseProxy{
		Transport: &http.Transport{DialContext: dialService, MaxIdleConnsPerHost: 4, IdleConnTimeout: idleTime},
		Rewrite: func(p *httputil.ProxyRequest) {
			p.SetURL(target)
			p.Out.Host = p.In.Host
		},
		ModifyResponse: func(r *http.Response) error {
			where := r.Header.Get("Location")
			if prefix == "" || where == "" {
				return nil
			}
			if u, err := url.Parse(where); err == nil && strings.HasPrefix(u.Path, "/") {
				u.Scheme, u.Host, u.Path = "", "", prefix+u.Path
				r.Header.Set("Location", u.String())
			}
			return nil
		},
		// Every frame at once.
		FlushInterval: -1,
		ErrorHandler: func(w http.ResponseWriter, _ *http.Request, _ error) {
			w.WriteHeader(http.StatusBadGateway)
		},
		ErrorLog: log.New(nothing{}, "", 0),
	}
}

type nothing struct{}

func (nothing) Write(p []byte) (int, error) { return len(p), nil }

func door(b backends) http.Handler {
	mqtt := proxy(b.mqtt, "")
	cameras := http.StripPrefix("/camera/webrtc", proxy(b.webrtc, "/camera/webrtc"))
	pictures := http.StripPrefix("/camera/mjpeg", proxy(b.mjpeg, "/camera/mjpeg"))
	web := proxy(b.web, "")
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		path := r.URL.Path
		if r.ContentLength != 0 {
			// For the body alone: the server lifts it once that is there.
			http.NewResponseController(w).SetReadDeadline(time.Now().Add(bodyTime))
			r.Body = http.MaxBytesReader(w, r.Body, bodyLimit)
			// Only WebRTC sends one. The app reads none: what it leaves would be the next request on a connection that
			// another client gets.
			if !strings.HasPrefix(path, "/camera/webrtc/") || r.Header.Get("Upgrade") != "" {
				w.Header().Set("Connection", "close")
				w.WriteHeader(http.StatusBadRequest)
				return
			}
		}
		if path == "/mqtt" {
			if !websocket(r) {
				w.WriteHeader(http.StatusUpgradeRequired)
				return
			}
			r.URL.Path, r.URL.RawPath = "/", ""
			mqtt.ServeHTTP(ending{w}, r)
			return
		}
		if r.Header.Get("Upgrade") != "" {
			w.WriteHeader(http.StatusBadRequest)
			return
		}
		switch {
		case strings.HasPrefix(path, "/camera/webrtc/"):
			cameras.ServeHTTP(w, r)
		case strings.HasPrefix(path, "/camera/mjpeg/") && r.Method == http.MethodGet:
			pictures.ServeHTTP(w, r)
		case !strings.HasPrefix(path, "/camera/") && (r.Method == http.MethodGet || r.Method == http.MethodHead):
			web.ServeHTTP(w, r)
		default:
			w.WriteHeader(http.StatusNotFound)
		}
	})
}

func server(b backends, cert tls.Certificate) *http.Server {
	return &http.Server{
		Handler:           door(b),
		ReadHeaderTimeout: headerTime,
		IdleTimeout:       idleTime,
		MaxHeaderBytes:    headerLimit,
		// Handshakes that fail are the rule: scanners, browsers before their exception.
		ErrorLog: log.New(nothing{}, "", 0),
		// A WebSocket needs HTTP/1.1.
		TLSConfig: &tls.Config{Certificates: []tls.Certificate{cert}, MinVersion: tls.VersionTLS12,
			NextProtos: []string{"http/1.1"}},
		TLSNextProto: map[string]func(*http.Server, *tls.Conn, http.Handler){},
	}
}

func main() {
	log.SetFlags(0)
	var b backends
	listen := flag.String("listen", ":8443", "address of the door")
	given := os.Getenv("CREDENTIALS_DIRECTORY")
	cert := flag.String("cert", filepath.Join(given, "cert"), "certificate (PEM)")
	key := flag.String("key", filepath.Join(given, "key"), "its key (PEM)")
	flag.StringVar(&b.mqtt, "mqtt", "127.0.0.1:9003", "listener of the broker, WebSocket")
	flag.StringVar(&b.webrtc, "webrtc", "127.0.0.1:8889", "WHEP")
	flag.StringVar(&b.mjpeg, "mjpeg", "127.0.0.1:8890", "MJPEG")
	flag.StringVar(&b.web, "web", "127.0.0.1:80", "the app")
	flag.Parse()
	pair, err := tls.LoadX509KeyPair(*cert, *key)
	if err != nil {
		log.Fatal(err)
	}
	l, err := net.Listen("tcp", *listen)
	if err != nil {
		log.Fatal(err)
	}
	log.Printf("open on %s", l.Addr())
	err = server(b, pair).ServeTLS(guarded(l), "", "")
	log.Print(err)
	os.Exit(1)
}
