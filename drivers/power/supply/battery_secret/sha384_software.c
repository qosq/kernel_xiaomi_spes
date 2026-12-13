/*******************************************************************************
* Copyright (C) 2017 Maxim Integrated Products, Inc., All Rights Reserved.
*
* Permission is hereby granted, free of charge, to any person obtaining a
* copy of this software and associated documentation files (the "Software"),
* to deal in the Software without restriction, including without limitation
* the rights to use, copy, modify, merge, publish, distribute, sublicense,
* and/or sell copies of the Software, and to permit persons to whom the
* Software is furnished to do so, subject to the following conditions:
*
* The above copyright notice and this permission notice shall be included
* in all copies or substantial portions of the Software.
*
* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
* OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
* IN NO EVENT SHALL MAXIM INTEGRATED BE LIABLE FOR ANY CLAIM, DAMAGES
* OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
* ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
* OTHER DEALINGS IN THE SOFTWARE.
*
* Except as contained in this notice, the name of Maxim Integrated
* Products, Inc. shall not be used except as stated in the Maxim Integrated
* Products, Inc. Branding Policy.
*
* The mere transfer of this software does not imply any licenses
* of trade secrets, proprietary technology, copyrights, patents,
* trademarks, maskwork rights, or any other form of intellectual
* property whatsoever. Maxim Integrated Products, Inc. retains all
* ownership rights.
*******************************************************************************
*/
//  SHA3_HMAC - HMAC using SHA3-256
#include "ucl_sha3.h"
#include "ucl_retdefs.h"
#include <linux/string.h>
#define SHA3_256_HMAC
#include "sha384_software.h"

static int sha3_256_hmac_phase(const unsigned char *pad,
			       const unsigned char *data,
			       int data_len, unsigned char *out)
{
	ucl_sha3_ctx_t ctx;
	int ret;

	ret = ucl_sha3_256_init(&ctx);
	if (ret != UCL_OK)
		goto out;
	ret = ucl_sha3_core(&ctx, pad, 136);
	if (ret != UCL_OK)
		goto out;
	ret = ucl_sha3_core(&ctx, data, (unsigned int)data_len);
	if (ret != UCL_OK)
		goto out;
	ret = ucl_sha3_finish(out, &ctx);

out:
	memzero_explicit(&ctx, sizeof(ctx));
	return ret;
}

//---------------------------------------------------------------------------
/// Compute HMAC using SHA3-256.
///
/// @param[in] key
/// buffer for key
/// @param[in] ken_len
/// length of key
/// @param[in] message
/// buffer for message
/// @param[in] msg_len
/// length of message
/// @param[out] mac
/// 32 byte output mac
///
/// Restrictions:
///  Key length limited to 32 bytes.
///  Message Length is limited to 512 bytes.
///
/// @return
/// TRUE - command successful @n
/// FALSE - command failed
///
int sha3_256_hmac(unsigned char *key, int key_len, unsigned char *message, int msg_len, unsigned char *mac)
{
	int i;
	int ret = 0;
	unsigned char thash[256];
	unsigned char tmac[256];

	int blocksize = 136;
	int hashsize = 32;
	unsigned char opad[136];
	unsigned char ipad[136];

	memset(opad, 0x5C, blocksize);
	memset(ipad, 0x36, blocksize);

	//  Check to see if key is larger then blocksize
	if (key_len < 0 || key_len > blocksize)
		goto out;

	// check for blocks too big
	if (msg_len < 0 || msg_len > 512)
		goto out;

	// Loop through bytes of ipad/opad and XOR with key
	for (i = 0; i < key_len; i++) {
		// XOR ipad with key
		ipad[i] ^= key[i];
		// XOR opad with key
		opad[i] ^= key[i];
	}

	// thash = hash(ipad || message)
	if (sha3_256_hmac_phase(ipad, message, msg_len, thash) != UCL_OK)
		goto out;

	// return hash(opad || thash)
	if (sha3_256_hmac_phase(opad, thash, hashsize, tmac) != UCL_OK)
		goto out;

	memcpy(mac, tmac, hashsize);
	ret = 1;

out:
	memzero_explicit(ipad, sizeof(ipad));
	memzero_explicit(opad, sizeof(opad));
	memzero_explicit(thash, sizeof(thash));
	memzero_explicit(tmac, sizeof(tmac));

	return ret;
}
