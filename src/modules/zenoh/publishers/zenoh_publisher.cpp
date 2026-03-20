#include "zenoh_publisher.hpp"
#include <drivers/drv_hrt.h>
#include <string.h>

Zenoh_Publisher::Zenoh_Publisher()
{
	this->_topic[0] = 0x0;
	memset(_gid, 0, sizeof(_gid));
}

Zenoh_Publisher::~Zenoh_Publisher()
{
	undeclare_publisher();
}

int Zenoh_Publisher::undeclare_publisher()
{
	z_undeclare_publisher(z_move(_pub));
	return 0;
}

int Zenoh_Publisher::declare_publisher(z_owned_session_t s, const char *keyexpr)
{
	strncpy(this->_topic, keyexpr, sizeof(this->_topic));
	z_view_keyexpr_t ke;
	z_view_keyexpr_from_str(&ke, this->_topic);
	if (z_declare_publisher(z_loan(s), &_pub, z_loan(ke), NULL) < 0) {
		printf("Unable to declare publisher for key expression!\n");
		return -1;
	}
	if (!z_internal_publisher_check(&_pub)) {
		printf("Unable to declare publisher for key expression!\n");
		return -1;
	}
	return 0;
}

int8_t Zenoh_Publisher::publish(const uint8_t *buf, int size)
{
	z_publisher_put_options_t options;
	z_publisher_put_options_default(&options);

	_seq_num++;
	uint8_t attachment_buf[33];
	int64_t ts = hrt_absolute_time();
	memcpy(attachment_buf, &_seq_num, 8);
	memcpy(attachment_buf + 8, &ts, 8);
	attachment_buf[16] = 16;
	memcpy(attachment_buf + 17, _gid, 16);

	z_owned_bytes_t z_attachment;
	z_bytes_copy_from_buf(&z_attachment, attachment_buf, sizeof(attachment_buf));
	options.attachment = z_move(z_attachment);

	z_owned_bytes_t payload;
	z_bytes_copy_from_buf(&payload, buf, size);
	return z_publisher_put(z_loan(_pub), z_move(payload), &options);
}

void Zenoh_Publisher::print()
{
	printf("Topic: %s\n", this->_topic);
}
