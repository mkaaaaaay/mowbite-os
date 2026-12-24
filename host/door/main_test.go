package main

import (
	"bufio"
	"crypto/ecdsa"
	"crypto/elliptic"
	"crypto/rand"
	"crypto/tls"
	"crypto/x509"
	"crypto/x509/pkix"
	"fmt"
	"io"
	"math/big"
	"net"
	"net/http"
	"net/http/httptest"
	"strings"
	"sync/atomic"
	"testing"
	"time"
)

func selfSigned(t *testing.T) tls.Certificate {
	t.Helper()
	key, err := ecdsa.GenerateKey(elliptic.P256(), rand.Reader)
	if err != nil {
		t.Fatal(err)
	}
	template := &x509.Certificate{SerialNumber: big.NewInt(1), Subject: pkix.Name{CommonName: "MowBite"},
		NotAfter: time.Now().Add(time.Hour)}
	der, err := x509.CreateCertificate(rand.Reader, template, template, &key.PublicKey, key)
	if err != nil {
		t.Fatal(err)
	}
	return tls.Certificate{Certificate: [][]byte{der}, PrivateKey: key}
}

// echo tells what of a request reached it; a WebSocket gets every byte back.
func echo(name string) http.Handler {
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if r.Header.Get("Upgrade") != "" {
			c, rw, _ := w.(http.Hijacker).Hijack()
			defer c.Close()
			fmt.Fprintf(rw, "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"+
				"X-Path: %s\r\n\r\n", r.URL.Path)
			rw.Flush()
			io.Copy(c, rw)
			return
		}
		body, err := io.ReadAll(r.Body)
		if err != nil {
			return
		}
		w.Header().Set("Location", r.URL.Query().Get("location"))
		w.Header().Set("Access-Control-Allow-Origin", "*")
		fmt.Fprintf(w, "%s %s %s %d", name, r.Method, r.URL.RequestURI(), len(body))
	})
}

// open starts a door before four services and returns its address.
func open(t *testing.T, all, each int) string {
	t.Helper()
	var b backends
	for name, at := range map[string]*string{"mqtt": &b.mqtt, "webrtc": &b.webrtc, "mjpeg": &b.mjpeg, "web": &b.web} {
		s := httptest.NewServer(echo(name))
		t.Cleanup(s.Close)
		*at = s.Listener.Addr().String()
	}
	return serve(t, b, all, each)
}

func serve(t *testing.T, b backends, all, each int) string {
	t.Helper()
	l, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	s := server(b, selfSigned(t))
	go s.ServeTLS(limit(l, all, each), "", "")
	t.Cleanup(func() { s.Close() })
	return l.Addr().String()
}

func dial(t *testing.T, address string) *tls.Conn {
	t.Helper()
	c, err := tls.Dial("tcp", address, &tls.Config{InsecureSkipVerify: true})
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { c.Close() })
	c.SetDeadline(time.Now().Add(5 * time.Second))
	return c
}

// ask sends the request line and fields as they are and returns the answer.
func ask(t *testing.T, address, head, body string) (*http.Response, string) {
	t.Helper()
	c := dial(t, address)
	fmt.Fprintf(c, "%s\r\nHost: mower\r\nContent-Length: %d\r\n\r\n%s", head, len(body), body)
	answer, err := http.ReadResponse(bufio.NewReader(c), nil)
	if err != nil {
		t.Fatalf("%q: %v", head, err)
	}
	text, _ := io.ReadAll(answer.Body)
	return answer, string(text)
}

func TestEachPathHasItsService(t *testing.T) {
	address := open(t, 100, 100)
	for head, want := range map[string]string{
		"GET / HTTP/1.1":                                      "web GET / 0",
		"HEAD /index.html HTTP/1.1":                           "",
		"GET /assets/a%2Fb.js?v=1 HTTP/1.1":                   "web GET /assets/a%2Fb.js?v=1 0",
		"GET /mqttx HTTP/1.1":                                 "web GET /mqttx 0",
		"GET /camera/mjpeg/camera/front/stream?t=ab HTTP/1.1": "mjpeg GET /camera/front/stream?t=ab 0",
		"POST /camera/webrtc/stereo/whep?t=ab HTTP/1.1":       "webrtc POST /stereo/whep?t=ab 0",
		"DELETE /camera/webrtc/stereo/whep/12 HTTP/1.1":       "webrtc DELETE /stereo/whep/12 0",
		"OPTIONS /camera/webrtc/talk/whip?t=ab HTTP/1.1":      "webrtc OPTIONS /talk/whip?t=ab 0",
		"GET http://other:9997/camera/webrtc/x/whep HTTP/1.1": "webrtc GET /x/whep 0",
	} {
		answer, text := ask(t, address, head, "")
		if answer.StatusCode != 200 || text != want {
			t.Errorf("%s: %d %q", head, answer.StatusCode, text)
		}
	}
	for head, want := range map[string]int{
		"POST / HTTP/1.1":                      404,
		"POST /camera/mjpeg/x HTTP/1.1":        404,
		"GET /camera/ HTTP/1.1":                404,
		"GET /camera/webrtc HTTP/1.1":          404,
		"GET /camera/other/x HTTP/1.1":         404,
		"GET /mqtt HTTP/1.1":                   426,
		"GET / HTTP/1.1\r\nUpgrade: websocket": 400,
		"CONNECT other:443 HTTP/1.1":           404,
	} {
		if answer, text := ask(t, address, head, ""); answer.StatusCode != want || text != "" {
			t.Errorf("%s: %d %q", head, answer.StatusCode, text)
		}
	}
}

func TestALocationKeepsThePathOfTheDoor(t *testing.T) {
	address := open(t, 100, 100)
	for given, want := range map[string]string{
		"/stereo/whep/12":                      "/camera/webrtc/stereo/whep/12",
		"http://127.0.0.1:8889/stereo/whep/12": "/camera/webrtc/stereo/whep/12",
		"12":                                   "12",
		"":                                     "",
	} {
		answer, _ := ask(t, address, "POST /camera/webrtc/stereo/whep?location="+given+" HTTP/1.1", "")
		if got := answer.Header.Get("Location"); got != want {
			t.Errorf("%q: %q", given, got)
		}
		if got := answer.Header["Access-Control-Allow-Origin"]; len(got) != 1 || got[0] != "*" {
			t.Errorf("Access-Control-Allow-Origin: %q", got)
		}
	}
}

func TestAWebSocketReachesTheBroker(t *testing.T) {
	c := dial(t, open(t, 100, 100))
	fmt.Fprint(c, "GET /mqtt HTTP/1.1\r\nHost: mower\r\nConnection: Upgrade\r\nUpgrade: WebSocket\r\n\r\n")
	in := bufio.NewReader(c)
	answer, err := http.ReadResponse(in, nil)
	if err != nil || answer.StatusCode != 101 || answer.Header.Get("X-Path") != "/" {
		t.Fatalf("%v %v", answer, err)
	}
	fmt.Fprint(c, "hello")
	got := make([]byte, 5)
	if _, err := io.ReadFull(in, got); err != nil || string(got) != "hello" {
		t.Fatalf("%q %v", got, err)
	}
}

func TestWhatIsTooBigEnds(t *testing.T) {
	address := open(t, 100, 100)
	if _, text := ask(t, address, "POST /camera/webrtc/x/whep HTTP/1.1", strings.Repeat("a", bodyLimit)); text !=
		fmt.Sprintf("webrtc POST /x/whep %d", bodyLimit) {
		t.Errorf("a body at the limit: %q", text)
	}
	if answer, _ := ask(t, address, "POST /camera/webrtc/x/whep HTTP/1.1", strings.Repeat("a", bodyLimit+1)); answer.
		StatusCode == 200 {
		t.Error("a body over the limit went through")
	}
	if answer, _ := ask(t, address, "GET / HTTP/1.1\r\nX: "+strings.Repeat("a", 2*headerLimit), ""); answer.
		StatusCode != 431 {
		t.Errorf("long fields: %d", answer.StatusCode)
	}
}

func TestAServiceThatIsDown(t *testing.T) {
	l, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	gone := l.Addr().String()
	l.Close()
	if answer, text := ask(t, serve(t, backends{gone, gone, gone, gone}, 100, 100), "GET / HTTP/1.1", ""); answer.
		StatusCode != 502 || text != "" {
		t.Errorf("%d %q", answer.StatusCode, text)
	}
}

func TestOnlyNewTLS(t *testing.T) {
	address := open(t, 100, 100)
	if c, err := tls.Dial("tcp", address, &tls.Config{InsecureSkipVerify: true, MinVersion: tls.VersionTLS10,
		MaxVersion: tls.VersionTLS11}); err == nil {
		c.Close()
		t.Error("TLS 1.1 was taken")
	}
	c, err := tls.Dial("tcp", address, &tls.Config{InsecureSkipVerify: true, NextProtos: []string{"h2", "http/1.1"}})
	if err != nil {
		t.Fatal(err)
	}
	defer c.Close()
	if got := c.ConnectionState().NegotiatedProtocol; got != "http/1.1" {
		t.Errorf("protocol %q", got)
	}
	// Without TLS nothing reaches a service.
	plain, err := net.Dial("tcp", address)
	if err != nil {
		t.Fatal(err)
	}
	defer plain.Close()
	plain.SetDeadline(time.Now().Add(5 * time.Second))
	fmt.Fprint(plain, "GET / HTTP/1.1\r\nHost: mower\r\n\r\n")
	if text, _ := io.ReadAll(plain); strings.Contains(string(text), "web") {
		t.Errorf("%q", text)
	}
}

// closed tells whether the other side ends c within the time.
func closed(c net.Conn, within time.Duration) bool {
	c.SetReadDeadline(time.Now().Add(within))
	_, err := io.Copy(io.Discard, c)
	timeout, ok := err.(net.Error)
	return !ok || !timeout.Timeout()
}

func TestNoDeviceTakesAllPlaces(t *testing.T) {
	address := open(t, 5, 3)
	for range 3 {
		dial(t, address)
	}
	over, err := net.Dial("tcp", address)
	if err != nil {
		t.Fatal(err)
	}
	defer over.Close()
	if !closed(over, 5*time.Second) {
		t.Error("a fourth connection of one address stayed")
	}
	l := limit(nil, 5, 3)
	for i, want := range []bool{true, true, true, false} {
		if l.take("a") != want {
			t.Errorf("connection %d of a", i)
		}
	}
	if !l.take("b") || !l.take("b") || l.take("b") {
		t.Error("the limit over all addresses")
	}
	l.leave("a")
	if !l.take("c") {
		t.Error("a place that is free again")
	}
}

// mowbite-host sees the door open however many others come.
func TestThisHostTakesNoPlace(t *testing.T) {
	for host, want := range map[string]bool{"127.0.0.1": true, "::1": true, "192.168.1.5": false, "fe80::1%eth0": false,
		"": false} {
		if loopback(host) != want {
			t.Error(host)
		}
	}
	l, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	full := guarded(l)
	full.all = 1
	full.take("192.168.1.5")
	s := server(backends{}, selfSigned(t))
	go s.ServeTLS(full, "", "")
	t.Cleanup(func() { s.Close() })
	for range 3 {
		if err := dial(t, l.Addr().String()).Handshake(); err != nil {
			t.Fatal(err)
		}
	}
	full.mu.Lock()
	defer full.mu.Unlock()
	if full.open != 1 {
		t.Errorf("%d open", full.open)
	}
}

func TestAPlaceIsFreeOnceOnly(t *testing.T) {
	l := limit(nil, 5, 3)
	l.take("a")
	l.take("a")
	one, two := net.Pipe()
	defer two.Close()
	p := &placed{Conn: one, leave: func() { l.leave("a") }}
	p.Close()
	p.Close()
	if l.open != 1 || l.from["a"] != 1 {
		t.Errorf("%d open, %d of a", l.open, l.from["a"])
	}
	l.leave("a")
	if len(l.from) != 0 {
		t.Error("an address without a connection is kept")
	}
}

// Half open, half a handshake, half a request: each ends by itself and gives its place back.
func TestWhoSaysNothingGoes(t *testing.T) {
	header, body := headerTime, bodyTime
	headerTime, bodyTime = time.Second, time.Second
	address := open(t, 100, 100)
	t.Cleanup(func() { headerTime, bodyTime = header, body })
	silent, err := net.Dial("tcp", address)
	if err != nil {
		t.Fatal(err)
	}
	defer silent.Close()
	begun, err := net.Dial("tcp", address)
	if err != nil {
		t.Fatal(err)
	}
	defer begun.Close()
	begun.Write([]byte{22, 3, 1, 2, 0, 1})
	half := dial(t, address)
	half.SetDeadline(time.Time{})
	fmt.Fprint(half, "GET / HTTP/1.1\r\nHost: mo")
	slow := dial(t, address)
	slow.SetDeadline(time.Time{})
	fmt.Fprint(slow, "POST /camera/webrtc/x/whep HTTP/1.1\r\nHost: mower\r\nContent-Length: 10\r\n\r\nab")
	for name, c := range map[string]net.Conn{"silent": silent, "handshake": begun, "fields": half, "body": slow} {
		t.Run(name, func(t *testing.T) {
			if !closed(c, headerTime+5*time.Second) {
				t.Error("still there")
			}
		})
	}
}

// What the app would leave of a body is the next request of its connection, and that serves other clients too.
func TestOnlyWebRTCTakesABody(t *testing.T) {
	address := open(t, 100, 100)
	for _, head := range []string{"GET / HTTP/1.1", "HEAD / HTTP/1.1", "GET /mqtt HTTP/1.1",
		"GET /mqtt HTTP/1.1\r\nConnection: Upgrade\r\nUpgrade: websocket", "GET /camera/mjpeg/x HTTP/1.1",
		"POST /camera/webrtc/x HTTP/1.1\r\nConnection: Upgrade\r\nUpgrade: x"} {
		if answer, _ := ask(t, address, head, "GET /b HTTP/1.1\r\nX: "); answer.StatusCode != 400 || !answer.Close {
			t.Errorf("%q: %d, closes %v", head, answer.StatusCode, answer.Close)
		}
	}
	c := dial(t, address)
	fmt.Fprint(c, "GET / HTTP/1.1\r\nHost: mower\r\nTransfer-Encoding: chunked\r\n\r\n5\r\nhello\r\n0\r\n\r\n")
	if answer, err := http.ReadResponse(bufio.NewReader(c), nil); err != nil || answer.StatusCode != 400 {
		t.Errorf("chunked: %v %v", answer, err)
	}
}

// A body that never comes holds no place, wherever it is refused.
func TestABodyThatDoesNotCome(t *testing.T) {
	body := bodyTime
	bodyTime = time.Second
	address := open(t, 100, 100)
	t.Cleanup(func() { bodyTime = body })
	for _, head := range []string{"GET /mqtt HTTP/1.1", "GET / HTTP/1.1\r\nUpgrade: x", "GET / HTTP/1.1",
		"POST / HTTP/1.1"} {
		c := dial(t, address)
		c.SetDeadline(time.Time{})
		fmt.Fprintf(c, "%s\r\nHost: mower\r\nContent-Length: 10\r\n\r\n", head)
		if !closed(c, bodyTime+5*time.Second) {
			t.Errorf("%q is still there", head)
		}
	}
}

// The time of the body is not the time of the answer: a camera takes its time to start.
func TestTheAnswerToABodyMayTakeLonger(t *testing.T) {
	body := bodyTime
	bodyTime = time.Second
	t.Cleanup(func() { bodyTime = body })
	slow := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		io.ReadAll(r.Body)
		select {
		case <-time.After(2 * bodyTime):
		case <-r.Context().Done():
		}
		fmt.Fprint(w, "there")
	}))
	t.Cleanup(slow.Close)
	at := slow.Listener.Addr().String()
	address := serve(t, backends{at, at, at, at}, 100, 100)
	if answer, text := ask(t, address, "POST /camera/webrtc/x/whep HTTP/1.1", "offer"); answer.StatusCode != 200 ||
		text != "there" {
		t.Errorf("%d %q", answer.StatusCode, text)
	}
}

// A client that is gone does not end its side: the broker did, and the place is free.
func TestTheBrokerEndsAWebSocket(t *testing.T) {
	end := endTime
	endTime = time.Second
	t.Cleanup(func() { endTime = end })
	broker := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		c, rw, _ := w.(http.Hijacker).Hijack()
		fmt.Fprint(rw, "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n\r\nbye")
		rw.Flush()
		c.Close()
	}))
	t.Cleanup(broker.Close)
	at := broker.Listener.Addr().String()
	l, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	places := limit(l, 100, 100)
	s := server(backends{at, at, at, at}, selfSigned(t))
	go s.ServeTLS(places, "", "")
	t.Cleanup(func() { s.Close() })
	c := dial(t, l.Addr().String())
	fmt.Fprint(c, "GET /mqtt HTTP/1.1\r\nHost: mower\r\nConnection: Upgrade\r\nUpgrade: websocket\r\n\r\n")
	in := bufio.NewReader(c)
	if _, err := http.ReadResponse(in, nil); err != nil {
		t.Fatal(err)
	}
	if last, err := io.ReadAll(in); err != nil || string(last) != "bye" {
		t.Errorf("%q %v", last, err)
	}
	until := time.Now().Add(endTime + 5*time.Second)
	for {
		places.mu.Lock()
		left := places.open
		places.mu.Unlock()
		if left == 0 {
			return
		}
		if time.Now().After(until) {
			t.Fatalf("%d places are still taken", left)
		}
		time.Sleep(50 * time.Millisecond)
	}
}

// Many ask for much and read nothing: what waits for them in the kernel stays small.
func TestAClientThatReadsNothingHoldsLittle(t *testing.T) {
	var sent atomic.Int64
	much := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, _ *http.Request) {
		block := make([]byte, 32<<10)
		for range 2048 {
			n, err := w.Write(block)
			sent.Add(int64(n))
			if err != nil {
				return
			}
		}
	}))
	t.Cleanup(much.Close)
	at := much.Listener.Addr().String()
	address := serve(t, backends{at, at, at, at}, 100, 100)
	raw, err := net.Dial("tcp", address)
	if err != nil {
		t.Fatal(err)
	}
	defer raw.Close()
	raw.(*net.TCPConn).SetReadBuffer(16 << 10)
	c := tls.Client(raw, &tls.Config{InsecureSkipVerify: true})
	fmt.Fprint(c, "GET / HTTP/1.1\r\nHost: mower\r\n\r\n")
	time.Sleep(time.Second)
	// The service has its own buffer for the sending side, up to 4 MB by default.
	if got := sent.Load(); got == 0 || got > 5<<20 {
		t.Errorf("%d bytes left the service", got)
	}
}

// stuck is a client that takes nothing.
type stuck struct {
	net.Conn
	until time.Time
}

func (s *stuck) SetWriteDeadline(t time.Time) error { s.until = t; return nil }
func (s *stuck) Write([]byte) (int, error)          { return 0, nil }

func TestEveryWriteHasAnEnd(t *testing.T) {
	s := &stuck{}
	(&placed{Conn: s}).Write([]byte("x"))
	if left := time.Until(s.until); left <= 0 || left > writeTime {
		t.Errorf("%v left", left)
	}
}
