// Build with gea build --board sticks3 from this directory. Exercise the
// native peer and audio track without requiring a signaling service.
const peer = new RTCPeerConnection()
const receiver = peer.addTransceiver('audio', { direction: 'recvonly' })
console.log(receiver.direction)
peer.close()
