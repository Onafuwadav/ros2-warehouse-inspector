// Login with a user that backend/manage.py has added

import { type FormEvent, useState } from 'react'
import { logIn } from '../backend'
import { Problem, SlowStart } from '../parts'

interface Props {
  backendUrl: string
  // An earlier login is not valid any more
  hasExpired: boolean
  onToken: (token: string) => void
}

export function LoginPage({ backendUrl, hasExpired, onToken }: Props) {
  const [error, setError] = useState(hasExpired ? 'Your login has expired, please log in again' : '')
  const [isBusy, setBusy] = useState(false)
  const submit = async (event: FormEvent<HTMLFormElement>) => {
    event.preventDefault()
    const form = new FormData(event.currentTarget)
    setBusy(true)
    setError('')
    try {
      onToken(
        await logIn(backendUrl, form.get('email') as string, form.get('password') as string),
      )
    } catch (e) {
      setError((e as Error).message)
      setBusy(false)
    }
  }
  return (
    <form className="panel login" onSubmit={submit}>
      <h1>Warehouse Inspector</h1>
      <label>
        Email
        <input name="email" type="email" autoComplete="username" required />
      </label>
      <label>
        Password
        <input name="password" type="password" autoComplete="current-password" required />
      </label>
      <Problem>{error}</Problem>
      {isBusy && <SlowStart />}
      <button type="submit" className="primary" disabled={isBusy}>
        Log in
      </button>
    </form>
  )
}
